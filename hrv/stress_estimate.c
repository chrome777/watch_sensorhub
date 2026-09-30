#include "stress_estimate.h"

#if (defined SENSOR_HUB_APP && defined USE_HRV_SERVICE_ALGO)

#include "math.h"
#include "sensor_board_api.h"

static int lmaxarg1, lmaxarg2;
#define LMAX(a, b) (lmaxarg1 = (a), lmaxarg2 = (b), (lmaxarg1 > lmaxarg2 ? \
                                                     lmaxarg1 : lmaxarg2))
static int lminarg1, lminarg2;
#define LMIN(a, b) (lminarg1 = (a), lminarg2 = (b), (lminarg1 < lminarg2 ? \
                                                     lminarg1 : lminarg2))
#define MOD(a, b)    while (a >= b) a -= b
#define MACC 4
#define SIGN(a, b) ((b) > 0.0 ? fabs(a) : -fabs(a))
static float sqrarg;
#define SQR(a) ((sqrarg = (a)) == 0.0 ? 0.0 : sqrarg * sqrarg)
#define SWAP(a, b) tempr = (a); (a) = (b); (b) = tempr

typedef struct TmDoR {
    float meanNN;
    float SDNN;
    float rMSSD;
    float PNN50;
}TimeDomainResult;

typedef struct FreqDoR {
    float TP;
    float VLFP;
    float LFP;
    float HFP;
    float NLFP;
    float NHFP;
    float LFHF;
}FreqDomainResult;

typedef struct {
    unsigned int rrinterval[RRINTERVNUM];
    unsigned int strenuous_action;
    unsigned int moderate_action;
    unsigned int count;
}RRLIST;

RRLIST RRList;

static short StressEstimate(float *y, float *x, unsigned int ndata, unsigned int gender, StressAssess *stressAssess);
static short RRfilter(float *RRy, float *RRx, unsigned int ndata, float *filty, float *filtx, unsigned int *lenNN);
static void MoveMean(float *data, unsigned int start, float *sumNum, unsigned int movwin, float *aver, float *SD, short *flag);
static void meanfun(float *data, unsigned int len, float *aver, float *SD, unsigned int varflag);

static unsigned TimeDomainIndex(float *y, unsigned int lenNN, TimeDomainResult *TimeResult);
static unsigned FreqDomainIndex(float *freq, float *psdx, unsigned int psdLen, FreqDomainResult *FreqResult);
static unsigned CalStressScore(TimeDomainResult *TimeResult, FreqDomainResult *FreqResult, StressAssess *stressAssess, unsigned int gender);

static void calLombPsd(float *x, float *y, unsigned int lenNN, float **freq, float **psdx, unsigned int *psdLen);
static void fasper(float x[], float y[], unsigned int n, float ofac, float hifac, float wk1[],
                   float wk2[], unsigned int nwk, unsigned int *nout, unsigned int *jmax, float *prob);
static void spread(float y, float yy[], unsigned int n, float x, int m);
static void avevar(float *data, unsigned int n, float *ave, float *var);
static void realft(float data[], unsigned int n, int isign);
static void four1(float data[], unsigned int nn, int isign);
static unsigned int input(unsigned int npts, unsigned int nmax);
static void zeromean(float *y, unsigned int n);

static float pwr;
HRV_CB hrv_back;

/* age unused, for remove warning. */
#if 0
static unsigned int gender, age;
void Global_Init(unsigned int gen, unsigned int age_var)
{
    if (gen >= 0 && gen <= 1) {
        gender = gen;
    }
    else {
        gender = 1;
    }
    if (age_var >= 0 && gen <= 120) {
        age = age_var;
    }
    else {
        age = 20;
    }
}

#endif
static unsigned int gender;
void Global_Init(unsigned int gen, unsigned int age_var)
{
    (void)age_var;

    if (gen <= 1) {
        gender = gen;
    }
    else {
        gender = 1;
    }
}

void HRV_Init(void)
{
    memset(&RRList, 0, sizeof(RRList));
    /*hrv_back = NULL; */
}

static short StressEstimate(float *RRx, float *RRy, unsigned int ndata, unsigned int gender, StressAssess *stressAssess)
{
    unsigned int lenNN[1] = { ndata };

    /* unused */
/*    short RRfiltreust; */
    float rr[ndata];
    float tm[ndata];

    if (*lenNN < 50) {
        return 0;
    }

    /*RRfiltreust = RRfilter(RRy, RRx, ndata, rr, tm, lenNN); */
    RRfilter(RRy, RRx, ndata, rr, tm, lenNN);

    TimeDomainResult TimeResult = { 0 };

    TimeDomainIndex(rr, *lenNN, &TimeResult);

    float *freq = NULL;
    float *psdx = NULL;
    unsigned int psdLen = 0;

    calLombPsd(tm, rr, *lenNN, &freq, &psdx, &psdLen);
    FreqDomainResult FreqResult = { 0 };

    FreqDomainIndex(freq, psdx, psdLen, &FreqResult);

    CalStressScore(&TimeResult, &FreqResult, stressAssess, gender);

    if (freq) {
        free(freq);
    }
    if (psdx) {
        free(psdx);
    }
    return 1;
}

/*static unsigned short GetARRStatus(unsigned int gender, StressAssess *stressAssess) */
static Arrhythmia GetARRStatus(void)
{

    unsigned int k = 0, bpm = 0, premature_flag = 0;
    unsigned int diffData[RRList.count - 4];

    unsigned int curr_diff = 0, pre_diff = 0, diff_13 = 0, diff_24 = 0;
    unsigned int diff_value = 0;
    Arrhythmia HRV_ARR = NORMAL;
    double mae_diff = 0.0;

    for (k = 0; k < RRList.count - 4; k++) {
        pre_diff = abs(RRList.rrinterval[k] - RRList.rrinterval[k + 1]);
        curr_diff = abs(RRList.rrinterval[k + 2] - RRList.rrinterval[k + 3]);
        pre_diff = abs(RRList.rrinterval[k] - RRList.rrinterval[k + 1]);
        diff_13 = abs(RRList.rrinterval[k] - RRList.rrinterval[k + 2]);
        diff_24 = abs(RRList.rrinterval[k + 1] - RRList.rrinterval[k + 3]);
        if (pre_diff > 200 && curr_diff > 200 && diff_13 < 40 && diff_24 < 40) {
            premature_flag++;
        }
        diffData[k] = abs(RRList.rrinterval[k] - RRList.rrinterval[k + 1]);
        diff_value += diffData[k];
    }
    if (premature_flag >= 3) {
        HRV_ARR = PREMATURE;
        return HRV_ARR;
    }
    mae_diff = sqrt(diff_value * 1.0 / ((RRList.count - 4) * 1.0)); /*MAE */
    if (mae_diff > 50.0) {
        HRV_ARR = ATRIAL_FIBRILLATION;
        return HRV_ARR;
    }
    for (k = 0; k < RRList.count; k++) {
        bpm += RRList.rrinterval[k];
    }
    bpm = 60000 / (bpm / RRList.count);

    if (bpm < 45) {
        HRV_ARR = TACHYCARDIA;
    }
    else if (bpm > 120) {
        HRV_ARR = BRADYCARDIA;
    }

    return HRV_ARR;
}

void HRV_Register_Callback(HRV_CB cb)
{
    hrv_back = cb;
}

/**
 * reference:
 * https://www.frontiersin.org/articles/10.3389/fpubh.2017.00258/full
 */
void HRV_Data_In(stress_sensor_data_t sensorData, StressAssess *result)
{
#if 0
    if (!is_algo_enabled()) {
        return;
    }
#endif
    RRList.rrinterval[RRList.count++] = (unsigned int)sensorData.rri;
    if (sensorData.acc >= 3500) {
        RRList.strenuous_action++;
    }
    else if (sensorData.acc >= 1500) {
        RRList.moderate_action++;
    }

    if (RRList.count == 0 || RRList.count < RRINTERVNUM) {
        return;
    }

    unsigned int k;
    /*unsigned int gender = 1; */
    float RRx[RRList.count];
    float RRy[RRList.count];
    StressAssess HRV = { 0, 0, 0, 0, 0, 0, NORMAL };

    if (RRList.moderate_action > 40 || RRList.strenuous_action > 10) {
        hrv_back(HRV);
        return;
    }

/*    HRV->ARR = GetARRStatus(RRList.count, gender); */
    HRV.ARR = (Arrhythmia)GetARRStatus();

    RRx[0] = (float)RRList.rrinterval[0] * 0.001f;
    RRy[0] = RRx[0];
    for (k = 1; k < RRList.count; k++) {
        RRx[k] = (float)RRList.rrinterval[k] * 0.001f;
        RRy[k] = RRy[k - 1] + RRx[k];
    }
    StressEstimate(RRy, RRx, RRList.count, gender, &HRV);

    hrv_back(HRV);
    memcpy(result, &HRV, sizeof(StressAssess));
    HRV_Init();
}

static unsigned CalStressScore(TimeDomainResult *TimeResult, FreqDomainResult *FreqResult, StressAssess *stressAssess, unsigned int gender)
{
    float sdnn = TimeResult->SDNN;
    float lfhf = FreqResult->LFHF;

    float PsyCoeff[6] = { 0.00013634f, -0.012155f, 0.342251f, -4.101544f, 25.459098f, -4.229728f };
    float PhiCoeff[6] = { -212851479.906282f, 79954556.522764f, -11694985.595653f, 837199.087116f,
                          -29738.893476f, 453.030602f };
    float AntiStressCoeff[7];
    float StressIndexCoeff[3];

    float PsyStresstmp = 0.0f;
    float PhiStresstmp = 0.0f;
    float StressIndextmp = 0.0f;
    float AntiStresstmp = 0.0f;
    float HeartFunAgetmp = 0.0f;

    if (lfhf < 15.6f) {
        PsyStresstmp = (float)(PsyCoeff[0] * pow(lfhf, 5) + PsyCoeff[1] * pow(lfhf, 4) + PsyCoeff[2] * pow(lfhf, 3)
                               + PsyCoeff[3] * pow(lfhf, 2) + PsyCoeff[4] * lfhf + PsyCoeff[5]);
    }
    else {
        PsyStresstmp = 100.0f;
    }
    if (PsyStresstmp > 100.0f) {
        PsyStresstmp = 100.0f;
    }
    if (PsyStresstmp < 5.0f) {
        PsyStresstmp = 5.0f;
    }

    if (sdnn < 0.125f && sdnn > 0.021f) {
        PhiStresstmp = (float)(PhiCoeff[0] * pow(sdnn, 5) + PhiCoeff[1] * pow(sdnn, 4) + PhiCoeff[2] * pow(sdnn, 3)
                               + PhiCoeff[3] * pow(sdnn, 2) + PhiCoeff[4] * pow(sdnn, 1) + PhiCoeff[5]);
    }
    else if (sdnn <= 0.021f) {
        PhiStresstmp = 100.0f;
    }
    else {
        PhiStresstmp = 0.0f;
    }
    if (PhiStresstmp > 100.0f) {
        PhiStresstmp = 100.0f;
    }
    if (PhiStresstmp < 5.0f) {
        PhiStresstmp = 5.0f;
    }

    float x1;

    x1 = 1 / PhiStresstmp;

    if (lfhf >= 1.5f) {
        AntiStressCoeff[0] = 1564.721182f;
        AntiStressCoeff[1] = -9330.319512f;
        AntiStressCoeff[2] = 0.132444f;
        AntiStressCoeff[3] = -0.618092f;

        if (x1 > 0.09091f) {
            x1 = 0.09091f;
        }

        AntiStresstmp = (float)(AntiStressCoeff[0] * x1 + AntiStressCoeff[1] * pow(x1, 2)
                                + AntiStressCoeff[2] * PsyStresstmp + AntiStressCoeff[3]);

        StressIndexCoeff[0] = 0.7042f;
        StressIndexCoeff[1] = -0.1417f;
        StressIndexCoeff[2] = 29.8287f;
    }
    else {
        AntiStressCoeff[0] = 12096.6743f;
        AntiStressCoeff[1] = -356291.682641f;
        AntiStressCoeff[2] = -5.875523f;
        AntiStressCoeff[3] = 0.579685f;
        AntiStressCoeff[4] = 3704751.281339f;
        AntiStressCoeff[5] = -0.014866f;
        AntiStressCoeff[6] = -83.764646f;

        AntiStresstmp = (float)(AntiStressCoeff[0] * x1 + AntiStressCoeff[1] * pow(x1, 2) + AntiStressCoeff[2] * PsyStresstmp +
                                AntiStressCoeff[3] * pow(PsyStresstmp, 2) + AntiStressCoeff[4] * pow(x1, 3) + AntiStressCoeff[5] * pow(PsyStresstmp, 3) + AntiStressCoeff[6]);

        StressIndexCoeff[0] = 0.3181f;
        StressIndexCoeff[1] = -0.5797f;
        StressIndexCoeff[2] = 58.6970f;
    }

    if (AntiStresstmp > 100.0f) {
        AntiStresstmp = 100.0f;
    }
    if (AntiStresstmp < 5.0f) {
        AntiStresstmp = 5.0f;
    }

    StressIndextmp = StressIndexCoeff[0] * PhiStresstmp + StressIndexCoeff[1] * AntiStresstmp + StressIndexCoeff[2];
    if (StressIndextmp > 100.0f) {
        StressIndextmp = 100.0f;
    }
    if (StressIndextmp < 5.0f) {
        StressIndextmp = 5.0f;
    }

    float Agecoef[5];

    x1 = sdnn;
    if (gender == 1) {
        Agecoef[0] = 2.049e+05f;
        Agecoef[1] = -1.257e+05f;
        Agecoef[2] = 2.729e+04f;
        Agecoef[3] = -2648.0f;
        Agecoef[4] = 114.1f;

        HeartFunAgetmp = (float)(Agecoef[0] * pow(x1, 4) + Agecoef[1] * pow(x1, 3)
                                 + Agecoef[2] * pow(x1, 2) + Agecoef[3] * x1 + Agecoef[4]);
    }
    else {  /*Ů */
        Agecoef[0] = 6.112e+05f;
        Agecoef[1] = -3.004e+05f;
        Agecoef[2] = 5.217e+04f;
        Agecoef[3] = -3909.0f;
        Agecoef[4] = 126.0f;

        HeartFunAgetmp = (float)(Agecoef[0] * pow(x1, 4) + Agecoef[1] * pow(x1, 3)
                                 + Agecoef[2] * pow(x1, 2) + Agecoef[3] * x1 + Agecoef[4]);
    }

    if (HeartFunAgetmp <= 20) {
        HeartFunAgetmp = 1;
    }
    else if (HeartFunAgetmp <= 40) {
        HeartFunAgetmp = 2;
    }
    else if (HeartFunAgetmp <= 60) {
        HeartFunAgetmp = 3;
    }
    else if (HeartFunAgetmp <= 70) {
        HeartFunAgetmp = 4;
    }
    else if (HeartFunAgetmp > 70) {
        HeartFunAgetmp = 5;
    }
    stressAssess->ANSBalance = lfhf;
    stressAssess->PsyStress = (unsigned int)(PsyStresstmp + 0.5f);
    stressAssess->PhiStress = (unsigned int)(PhiStresstmp + 0.5f);
    stressAssess->StressIndex = (unsigned int)(StressIndextmp + 0.5f);
    stressAssess->AntiStress = (unsigned int)(AntiStresstmp + 0.5f);
    stressAssess->HeartFunAge = (unsigned int)HeartFunAgetmp;

    return 1;
}

static unsigned FreqDomainIndex(float *freq, float *psdx, unsigned int psdLen, FreqDomainResult *FreqResult)
{
    unsigned int result = 0;

    float TPtmp = 0;
    float VLFPtmp = 0;
    float LFPtmp = 0;
    float HFPtmp = 0;
    float NLFPtmp = 0;
    float NHFPtmp = 0;
    float LFHFtmp = 0;

    float freqresolution = 0;

    if (*(freq + psdLen - 1) < 0.1f) {
        return 0;
    }

    freqresolution = *(freq + 1) - *(freq + 0);

    unsigned TPFindex[2];
    unsigned VLFindex[2];
    unsigned LFindex[2];
    unsigned HFindex[2];

    TPFindex[0] = 0;
    VLFindex[0] = 0;
    LFindex[0] = 0;
    HFindex[0] = 0;
    TPFindex[1] = 0;
    VLFindex[1] = 0;
    LFindex[1] = 0;
    HFindex[1] = 0;
    unsigned i = 0;

    for (; i < psdLen; i++) {
        if (*(freq + i) <= 0.04f) {
            VLFindex[1] = i;
            LFindex[0] = i + 1;
        }
        else if (*(freq + i) > 0.04f && *(freq + i) <= 0.15f) {
            LFindex[1] = i;
            HFindex[0] = i + 1;
        }
        else if (*(freq + i) > 0.15f && *(freq + i) <= 0.4f) {
            HFindex[1] = i;
            TPFindex[1] = i;
        }
        else {
            TPFindex[1] = psdLen;
        }
    }

    for (i = 0; i < TPFindex[1]; i++) {
        TPtmp += *(psdx + i);
        if (i <= VLFindex[1]) {
            VLFPtmp += *(psdx + i);
        }
        if (i > LFindex[0] && i <= LFindex[1]) {
            LFPtmp += *(psdx + i);
        }
        if (i > HFindex[0] && i <= HFindex[1]) {
            HFPtmp += *(psdx + i);
        }
    }

    NLFPtmp = LFPtmp / (LFPtmp + HFPtmp);
    NHFPtmp = HFPtmp / (LFPtmp + HFPtmp);
    LFHFtmp = LFPtmp / HFPtmp;

    FreqResult->TP = TPtmp * freqresolution;
    FreqResult->VLFP = VLFPtmp * freqresolution;
    FreqResult->LFP = LFPtmp * freqresolution;
    FreqResult->HFP = HFPtmp * freqresolution;
    FreqResult->NLFP = NLFPtmp;
    FreqResult->NHFP = NHFPtmp;
    FreqResult->LFHF = LFHFtmp;

    result = 1;
    return result;
}

static void MoveMean(float *data, unsigned int start, float *sumNum, unsigned int movwin, float *aver, float *SD, short *flag)
{
    unsigned int j, len = 2 * movwin + 1;
    float var, s, ep;

    if (*flag == 1) {
        for (*aver = 0.0, j = start - movwin; j <= start + movwin; j++) {
            *sumNum += data[j];
            *flag = 0;
        }
    }
    else {
        *sumNum = *sumNum - data[start - 1 - movwin] + data[start + movwin];
    }

    *aver = *sumNum / len;

    var = ep = 0.0;
    for (j = start - movwin; j <= start + movwin; j++) {
        s = data[j] - *aver;
        ep += s;
        var += s * s;
    }
    var = (var - ep * ep / len) / (len - 1);
    *SD = (float)sqrt(var);
}

static void meanfun(float *data, unsigned int len, float *aver, float *SD, unsigned int varflag)
{
    if (len < 2) {
        return;
    }
    unsigned int j;
    float var, s, ep, sum = 0;

    for (j = 0; j < len; j++) {
        sum += data[j];
    }

    *aver = sum / (float)len;

    if (varflag == 1) {
        var = ep = 0.0;
        for (j = 0; j < len; j++) {
            s = data[j] - *aver;
            ep += s;
            var += s * s;
        }
        var = (var - ep * ep / len) / (len - 1);
        *SD = (float)sqrt(var);
    }
    else {
        *SD = 0;
    }
}

static unsigned TimeDomainIndex(float *y, unsigned int lenNN, TimeDomainResult *TimeResult)
{
    unsigned int Result = 0;
    float meanNNtmp = 0;
    float SDNNtmp = 0;
    float rMSSDtmp = 0;
    float NN50tmp = 0;
    float PNN50tmp = 0;

    if (lenNN < 2) {
        return 0;
    }

    meanfun(y, lenNN, &meanNNtmp, &SDNNtmp, 1);

    unsigned i;
    float tmp = 0;
    float diffNN[lenNN - 1];
    float diffNN2[lenNN - 1];

    for (i = 0; i < lenNN - 1; i++) {
        *(diffNN + i) = *(y + i + 1) - *(y + i);
        if (*(diffNN + i) > 0.05f) {
            NN50tmp++;
        }
        *(diffNN2 + i) = *(diffNN + i) * *(diffNN + i);
    }
    PNN50tmp = NN50tmp / (float)(lenNN - 1);

    meanfun(diffNN2, lenNN - 1, &rMSSDtmp, &tmp, 0);

    rMSSDtmp = (float)sqrt(rMSSDtmp);

    TimeResult->meanNN = meanNNtmp;
    TimeResult->SDNN = SDNNtmp;
    TimeResult->rMSSD = rMSSDtmp;
    TimeResult->PNN50 = PNN50tmp;

    Result = 1;
    return Result;
}

static short RRfilter(float *RRy, float *RRx, unsigned int ndata, float *filty, float *filtx, unsigned int *lenNN)
{
    unsigned short j = 0;
    unsigned short toalNum[1] = { 0 };
    short flag[1] = { 1 };
    float aver[1] = { 0 };
    float SD[1] = { 0 };
    float sumNum[1] = { 0 };
    float NNxx[ndata];
    float NNyy[ndata];

    for (unsigned int i = 0; i < ndata; i++) {

        filtx[i] = 0;
        filty[i] = 0;
        if (*(RRy + i) < 2.0f && *(RRy + i) > 0.4f) {
            if (j > 0) {
                if (fabs(*(RRy + i) - *(RRy + i - 1)) < 0.3f * *(NNyy + j - 1)) {
                    *(NNxx + j) = *(RRx + i);
                    *(NNyy + j) = *(RRy + i);
                    j++;
                }
            }
            else {
                *(NNxx + j) = *(RRx + i);
                *(NNyy + j) = *(RRy + i);
                j++;
            }
        }
    }
    *toalNum = j;

    float NNx[*toalNum];
    float NNy[*toalNum];

    short filtstart = 20, movwin = 20;

    if (*toalNum <= filtstart) {
        return -1;
    }

    short filtend = *toalNum - 1 - movwin;

    j = filtstart;
    for (short i = filtstart; i <= filtend; i++) {
        MoveMean(NNyy, i, sumNum, movwin, aver, SD, flag);
        if (NNyy[i] < 1.2f * *aver && NNyy[i] > 0.8f * *aver) {
            if (fabs(NNyy[i] - NNyy[i - 1]) < 5 * *SD) {
                *(NNx + j) = *(NNxx + i);
                *(NNy + j) = *(NNyy + i);
                j++;
            }
        }
    }
    *toalNum = j;

    unsigned short ii, k;

    for (ii = 0; ii < filtstart; ii++) {
        *(filtx + ii) = *(NNxx + ii);
        *(filty + ii) = *(NNyy + ii);
    }
    for (; ii < *toalNum; ii++) {
        *(filtx + ii) = *(NNx + ii);
        *(filty + ii) = *(NNy + ii);
    }
    k = filtend + 1;
    *lenNN = *toalNum + movwin;
    for (; ii < *lenNN; ii++) {
        *(filtx + ii) = *(NNxx + k);
        *(filty + ii) = *(NNyy + k);
        k++;
    }

    return 1;
}

static void calLombPsd(float *tm, float *rr, unsigned int lenNN, float **freq, float **psdx, unsigned int *psdLen)
{
    unsigned nmax = 64;
    float prob;
    int sflag = 0, zflag = 0;
    unsigned int n, nout, jmax;

    nmax = input(lenNN, nmax);
    float xt[nmax + 1];
    float yt[nmax + 1];
    float *x = xt + 1;
    float *y = yt + 1;
    unsigned int wk_size = 4 * MACC * nmax;
    float wk1t[wk_size + 1];
    float wk2t[wk_size + 1];
    float *wk1 = wk1t + 1;
    float *wk2 = wk2t + 1;

    for (unsigned jt = 0; jt < lenNN; jt++) {
        *(x + jt) = *(tm + jt);
        *(y + jt) = *(rr + jt);
    }

    if (zflag) {
        zeromean(y, lenNN);
    }

    fasper(x - 1, y - 1, lenNN, 2.0, 1.0, wk1 - 1, wk2 - 1, 4 * MACC * nmax, &nout, &jmax, &prob);
    float *freqtmp = (float *)malloc(nout * sizeof(float));

    if (freqtmp == NULL) {
        printf("[%s, %d] malloc failed\r\n", __func__, __LINE__);
        return;
    }

    float *psdxtmp = (float *)malloc(nout * sizeof(float));

    if (psdxtmp == NULL) {
        printf("[%s, %d] malloc failed\r\n", __func__, __LINE__);
        free(freqtmp);
        return;
    }

    if (sflag) {

        pwr /= 4;
    }
    else {
        for (n = 0; n < nout; n++) {

            *(freqtmp + n) = *(wk1 + n);
            *(psdxtmp + n) = *(wk2 + n);
            *psdLen = nout;
        }
    }

    *freq = freqtmp;
    *psdx = psdxtmp;

}

static unsigned int input(unsigned int npts, unsigned int nmax)
{
    while (npts >= nmax) {
        unsigned int nmaxt = nmax << 1;
        nmax = nmaxt;
    }

    return nmax;
}

static void zeromean(float *y, unsigned int n)
{
    unsigned int i;
    float ysum = 0.0;

    for (i = 0; i < n; i++) {
        ysum += y[i];
    }
    ysum /= n;
    for (i = 0; i < n; i++) {
        y[i] -= ysum;
    }
}

static void fasper(float x[], float y[], unsigned int n, float ofac, float hifac, float wk1[],
                   float wk2[], unsigned int nwk, unsigned int *nout, unsigned int *jmax, float *prob)
{
    unsigned int j, k, ndim, nfreq, nfreqt;
    float ave, ck, ckk, cterm, cwt, den, df, effm, expy, fac, fndim, hc2wt,
          hs2wt, hypo, pmax, sterm, swt, var, xdif, xmax, xmin;

    *nout = (unsigned int)(0.5f * ofac * hifac * n);
    nfreqt = (unsigned int)(ofac * hifac * n * MACC);

    nfreq = 64;
    while (nfreq < nfreqt) {
        nfreq <<= 1;
    }
    ndim = nfreq << 1;
    if (ndim > nwk) {
        return;
    }
    avevar(y, n, &ave, &var);
    xmax = xmin = x[1];
    for (j = 2; j <= n; j++) {
        if (x[j] < xmin) {
            xmin = x[j];
        }
        if (x[j] > xmax) {
            xmax = x[j];
        }
    }
    xdif = xmax - xmin;
    for (j = 1; j <= ndim; j++) {
        wk1[j] = wk2[j] = 0.0;
    }
    fac = ndim / (xdif * ofac);
    fndim = (float)ndim;
    for (j = 1; j <= n; j++) {
        ck = (x[j] - xmin) * fac;
        MOD(ck, fndim);
        ckk = 2.0f * (ck++);
        MOD(ckk, fndim);
        ++ckk;
        spread(y[j] - ave, wk1, ndim, ck, MACC);
        spread(1.0f, wk2, ndim, ckk, MACC);
    }
    realft(wk1, ndim, 1);
    realft(wk2, ndim, 1);
    df = 1.0f / (xdif * ofac);
    pmax = -1.0f;
    for (k = 3, j = 1; j <= (*nout); j++, k += 2) {
        hypo = (float)sqrt(wk2[k] * wk2[k] + wk2[k + 1] * wk2[k + 1]);
        hc2wt = 0.5f * wk2[k] / hypo;
        hs2wt = 0.5f * wk2[k + 1] / hypo;
        cwt = (float)sqrt(0.5f + hc2wt);
        swt = (float)SIGN(sqrt(0.5f - hc2wt), hs2wt);
        den = 0.5f * n + hc2wt * wk2[k] + hs2wt * wk2[k + 1];
        cterm = (float)(SQR(cwt * wk1[k] + swt * wk1[k + 1]) / den);
        sterm = (float)(SQR(cwt * wk1[k + 1] - swt * wk1[k]) / (n - den));
        wk1[j] = j * df;
        wk2[j] = (cterm + sterm) / (2.0f * var);
        if (wk2[j] > pmax) {
            pmax = wk2[(*jmax = j)];
        }
    }
    expy = (float)exp(-pmax);
    effm = 2.0f * (*nout) / ofac;
    *prob = effm * expy;
    if (*prob > 0.01f) {
        *prob = 1.0f - (float)pow((float)(1.0f - expy), (float)effm);
    }
}

static void spread(float y, float yy[], unsigned int n, float x, int m)
{
    int ihi, ilo, ix, j, nden;
    static int nfac[11] = { 0, 1, 1, 2, 6, 24, 120, 720, 5040, 40320, 362880 };
    float fac;

    if (m > 10) {
        return;
    }

    ix = (int)x;
    if (x == (float)ix) {
        yy[ix] += y;
    }
    else {
        ilo = (float)LMIN(LMAX((int)(x - 0.5f * m + 1.0f), 1), n - m + 1);
        ihi = ilo + m - 1;
        nden = nfac[m];
        fac = x - ilo;
        for (j = ilo + 1; j <= ihi; j++) {
            fac *= (x - j);
        }
        yy[ihi] += y * fac / (nden * (x - ihi));
        for (j = ihi - 1; j >= ilo; j--) {
            nden = (nden / (j + 1 - ilo)) * (j - ihi);
            yy[j] += y * fac / (nden * (x - j));
        }
    }
}

static void avevar(float *data, unsigned int n, float *ave, float *var)
{
    unsigned int j;
    float s, ep;

    for (*ave = 0.0f, j = 1; j <= n; j++) {
        *ave += data[j];
    }
    *ave /= n;
    *var = ep = 0.0f;
    for (j = 1; j <= n; j++) {
        s = data[j] - (*ave);
        ep += s;
        *var += s * s;
    }
    *var = (*var - ep * ep / n) / (n - 1);
    pwr = *var;
}

static void realft(float data[], unsigned int n, int isign)
{
    unsigned int i, i1, i2, i3, i4, np3;
    float c1 = 0.5, c2, h1r, h1i, h2r, h2i;
    float wr, wi, wpr, wpi, wtemp, theta;

    theta = 3.141592653589793f / (float)(n >> 1);
    if (isign == 1) {
        c2 = -0.5f;
        four1(data, n >> 1, 1);
    }
    else {
        c2 = 0.5f;
        theta = -theta;
    }
    wtemp = (float)sin(0.5f * theta);
    wpr = -2.0f * wtemp * wtemp;
    wpi = (float)sin(theta);
    wr = 1.0f + wpr;
    wi = wpi;
    np3 = n + 3;
    for (i = 2; i <= (n >> 2); i++) {
        i4 = 1 + (i3 = np3 - (i2 = 1 + (i1 = i + i - 1)));
        h1r = c1 * (data[i1] + data[i3]);
        h1i = c1 * (data[i2] - data[i4]);
        h2r = -c2 * (data[i2] + data[i4]);
        h2i = c2 * (data[i1] - data[i3]);
        data[i1] = h1r + wr * h2r - wi * h2i;
        data[i2] = h1i + wr * h2i + wi * h2r;
        data[i3] = h1r - wr * h2r + wi * h2i;
        data[i4] = -h1i + wr * h2i + wi * h2r;
        wr = (wtemp = wr) * wpr - wi * wpi + wr;
        wi = wi * wpr + wtemp * wpi + wi;
    }
    if (isign == 1) {
        data[1] = (h1r = data[1]) + data[2];
        data[2] = h1r - data[2];
    }
    else {
        data[1] = c1 * ((h1r = data[1]) + data[2]);
        data[2] = c1 * (h1r - data[2]);
        four1(data, n >> 1, -1);
    }
}

static void four1(float data[], unsigned int nn, int isign)
{
    unsigned int n, mmax, m, j, istep, i;
    float wtemp, wr, wpr, wpi, wi, theta;
    float tempr, tempi;

    n = nn << 1;
    j = 1;
    for (i = 1; i < n; i += 2) {
        if (j > i) {
            SWAP(data[j], data[i]);
            SWAP(data[j + 1], data[i + 1]);
        }
        m = n >> 1;
        while (m >= 2 && j > m) {
            j -= m;
            m >>= 1;
        }
        j += m;
    }
    mmax = 2;
    while (n > mmax) {
        istep = mmax << 1;
        theta = isign * (6.28318530717959f / mmax);
        wtemp = (float)sin(0.5f * theta);
        wpr = -2.0f * wtemp * wtemp;
        wpi = (float)sin(theta);
        wr = 1.0f;
        wi = 0.0f;
        for (m = 1; m < mmax; m += 2) {
            for (i = m; i <= n; i += istep) {
                j = i + mmax;
                tempr = wr * data[j] - wi * data[j + 1];
                tempi = wr * data[j + 1] + wi * data[j];
                data[j] = data[i] - tempr;
                data[j + 1] = data[i + 1] - tempi;
                data[i] += tempr;
                data[i + 1] += tempi;
            }
            wr = (wtemp = wr) * wpr - wi * wpi + wr;
            wi = wi * wpr + wtemp * wpi + wi;
        }
        mmax = istep;
    }
}

#endif
