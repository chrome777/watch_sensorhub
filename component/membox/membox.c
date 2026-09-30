//#include "sasos.h"//暂时编译不过，先关闭
#include "los_list.h"
#include "membox.h"

#ifdef MEM_BOX_ENABLE
extern void LOS_RecordLR(UINTPTR *LR, UINT32 LRSize, UINT32 jumpCount, UINTPTR SP);

#define LOS_MEM_BOX_BACKTRACE_DEPTH  3
#define LOS_MEM_BOX_BACKTRACE_DEPTH_MAX  10
#define LOS_MEM_BOX_LIST_CNT      512
#define LOS_MEM_BOX_TASK_NAME_LIMIT 32
#define LOS_MEM_BOX_TOTAL_LIST_CNT  128

typedef struct {
    LOS_DL_LIST memBoxList;
    uint32_t memAddr;
    uint32_t memSize;
    uint32_t LR[LOS_MEM_BOX_BACKTRACE_DEPTH];
    uint32_t taskID;
    char taskName[LOS_MEM_BOX_TASK_NAME_LIMIT];
}LosMemBoxCB;

typedef struct {
    LOS_DL_LIST memBoxList;
    char taskName[LOS_MEM_BOX_TASK_NAME_LIMIT];
    uint32_t totalSize;
}LosMemTotal;

LosMemBoxCB *g_memBoxAll = NULL;
static LOS_DL_LIST g_memBoxList;
static LOS_DL_LIST g_unusedMemBoxList;
uint32_t g_memBoxInitDone = 0;

LosMemTotal *g_memBoxTotalAll = NULL;
static LOS_DL_LIST g_memBoxTotalList;
static LOS_DL_LIST g_unusedMemBoxTotalList;

void LosMemBoxUsage(void)
{
    LosMemBoxCB *memBoxNode;
    uint32_t cnt = 0;

    if (!g_memBoxInitDone) {
        printf("#### Need init MemBox before using it ####\n");
        return;
    }

    LOS_DL_LIST_FOR_EACH_ENTRY(memBoxNode, &g_memBoxList, LosMemBoxCB, memBoxList) {
        cnt++;
    }

    printf("######## memory box usage ########\n");
    printf("count:%d\n", cnt);
    printf("%32s%10s%15s%10s%15s%15s%15s\n", "taskName", "taskId", "addr", "size", "LR[0]", "LR[1]", "LR[2]");
    LOS_DL_LIST_FOR_EACH_ENTRY(memBoxNode, &g_memBoxList, LosMemBoxCB, memBoxList) {
        printf("%32s%10x%15p%10x%15p%15p%15p\n",
               memBoxNode->taskName, memBoxNode->taskID,
               memBoxNode->memAddr, memBoxNode->memSize,
               memBoxNode->LR[0], memBoxNode->LR[1], memBoxNode->LR[2]);
    }
}

void LosMemBoxTotalUsage(void)
{
    LOS_DL_LIST *unusedMemBoxTotal = NULL;
    LosMemBoxCB *memBoxNode;
    LosMemTotal *memBoxTotalNode;
    uint32_t intSave;

    uint32_t cnt = 0;

    if (!g_memBoxInitDone) {
        printf("#### Need init MemBox before using it ####\n");
        return;
    }

    intSave = sasos_irq_disable();

    if (LOS_ListEmpty(&g_unusedMemBoxTotalList)) {
        PRINTK("%s:unused mem box total is empty\n", __FUNCTION__);
        sasos_irq_restore(intSave);
        return;
    }

    LOS_DL_LIST_FOR_EACH_ENTRY(memBoxNode, &g_memBoxList, LosMemBoxCB, memBoxList) {
        if (cnt != 0) {
            LOS_DL_LIST_FOR_EACH_ENTRY(memBoxTotalNode, &g_memBoxTotalList, LosMemTotal, memBoxList) {
                if (!strcmp(memBoxTotalNode->taskName, memBoxNode->taskName)) {
                    memBoxTotalNode->totalSize += memBoxNode->memSize;
                    goto next;
                }
            }
        }

        unusedMemBoxTotal = LOS_DL_LIST_FIRST(&(g_unusedMemBoxTotalList));
        LOS_ListDelete(unusedMemBoxTotal);
        memBoxTotalNode = LOS_DL_LIST_ENTRY(unusedMemBoxTotal, LosMemTotal, memBoxList);
        memcpy(memBoxTotalNode->taskName, memBoxNode->taskName, sizeof(memBoxNode->taskName));
        memBoxTotalNode->totalSize = memBoxNode->memSize;
        LOS_ListHeadInsert(&g_memBoxTotalList, &memBoxTotalNode->memBoxList);
        cnt++;
next:
        continue;
    }

    printf("######## memory box total usage ########\n");
    printf("count:%d\n", cnt);
    printf("%32s%10s\n", "taskName", "size");

    for (int i = 0; i < cnt; i++) {
        LOS_DL_LIST *t = LOS_DL_LIST_FIRST(&(g_memBoxTotalList));
        memBoxTotalNode = LOS_DL_LIST_ENTRY(t, LosMemTotal, memBoxList);
        printf("%32s%10x\n", memBoxTotalNode->taskName, memBoxTotalNode->totalSize);
        LOS_ListDelete(t);
        LOS_ListHeadInsert(&g_unusedMemBoxTotalList, t);
    }

    sasos_irq_restore(intSave);

    return;
}

uint32_t LosMemBoxInit(void)
{
    uint16_t index;
    LosMemBoxCB *memBoxNode;

    LOS_ListInit(&g_memBoxList);
    LOS_ListInit(&g_unusedMemBoxList);

    g_memBoxAll = (LosMemBoxCB *)sasos_mem_malloc(LOS_MEM_BOX_LIST_CNT * sizeof(LosMemBoxCB));
    if (g_memBoxAll == NULL) {
        return 1;
    }

    for (index = 0; index < LOS_MEM_BOX_LIST_CNT; index++) {
        memBoxNode = ((LosMemBoxCB *)g_memBoxAll) + index;
        LOS_ListTailInsert(&g_unusedMemBoxList, &memBoxNode->memBoxList);
    }

    LosMemTotal *memBoxTotalNode;

    LOS_ListInit(&g_memBoxTotalList);
    LOS_ListInit(&g_unusedMemBoxTotalList);

    g_memBoxTotalAll = (LosMemTotal *)sasos_mem_malloc(LOS_MEM_BOX_TOTAL_LIST_CNT * sizeof(LosMemTotal));
    if (g_memBoxTotalAll == NULL) {
        return 1;
    }

    for (index = 0; index < LOS_MEM_BOX_TOTAL_LIST_CNT; index++) {
        memBoxTotalNode = ((LosMemTotal *)g_memBoxTotalAll) + index;
        LOS_ListTailInsert(&g_unusedMemBoxTotalList, &memBoxTotalNode->memBoxList);
    }

    g_memBoxInitDone = 1;

    return 0;
}

uint32_t LosMemBoxAdd(void *addr, uint32_t size)
{
    LosMemBoxCB *memBoxNode;
    LOS_DL_LIST *unusedMemBox = NULL;
    uint32_t intSave, index;
    unsigned int LR[LOS_MEM_BOX_BACKTRACE_DEPTH];

    if (!g_memBoxInitDone) {
        printf("#### Need init MemBox before using it ####\n");
        return 1;
    }

    intSave = sasos_irq_disable();
    LOS_RecordLR(LR, LOS_MEM_BOX_BACKTRACE_DEPTH, 2, 0);//函数应该变为riot-os的函数

    if (LOS_ListEmpty(&g_unusedMemBoxList)) {
        sasos_irq_restore(intSave);
        printf("%s:unused mem box is empty\n", __FUNCTION__);
        return 1;
    }

    unusedMemBox = LOS_DL_LIST_FIRST(&(g_unusedMemBoxList));
    LOS_ListDelete(unusedMemBox);
    memBoxNode = LOS_DL_LIST_ENTRY(unusedMemBox, LosMemBoxCB, memBoxList);
    memBoxNode->memAddr = (uint32_t)addr;
    /*PRINTK("memAddr:0x%x\n", memBoxNode->memAddr); */
    memBoxNode->memSize = size;

    for (index = 0; index < LOS_MEM_BOX_BACKTRACE_DEPTH; index++) {
        memBoxNode->LR[index] = LR[index];
    }

    kernel_pid_t cur_pid = sasos_thread_getpid();

    if (cur_pid) {
        printf("taskName = %s taskId = %u, addr=%p, size=%d\n",
               thread_getname(cur_pid), cur_pid, addr, size);
        memBoxNode->taskID = cur_pid;
        strcpy_s(memBoxNode->taskName, LOS_MEM_BOX_TASK_NAME_LIMIT, thread_getname(cur_pid));
    }
    else {
        printf("taskName = %s taskId = %u, addr=%p, size=%d\n", "NONE", 0xFFFF, addr, size);
        memBoxNode->taskID = 0xFFFF;
        strcpy_s(memBoxNode->taskName, LOS_MEM_BOX_TASK_NAME_LIMIT, "NONE");
    }

    LOS_ListHeadInsert(&g_memBoxList, &memBoxNode->memBoxList);
    sasos_irq_restore(intSave);

    return 0;
}

void LosMemBoxDel(void *addr)
{
    LosMemBoxCB *memBoxNode;
    uint32_t intSave;

    if (!g_memBoxInitDone) {
        printf("#### Need init MemBox before using it ####\n");
        return;
    }

    intSave = sasos_irq_disable();
    /* search addr */
    LOS_DL_LIST_FOR_EACH_ENTRY(memBoxNode, &g_memBoxList, LosMemBoxCB, memBoxList) {
        /*
           printf("%s:memBoxNode->memAddr:0x%x, size:%d, taskName:%s\n",
                __FUNCTION__, memBoxNode->memAddr, memBoxNode->memSize, memBoxNode->taskName);
         */
        if (memBoxNode->memAddr == (uint32_t)addr) {
            /* found */
            printf("free %p, found the node\n", addr);
            LOS_ListDelete(&memBoxNode->memBoxList);
            LOS_ListHeadInsert(&g_unusedMemBoxList, &memBoxNode->memBoxList);
            sasos_irq_restore(intSave);
            return;
        }
    }

    sasos_irq_restore(intSave);

    return;
}

#endif
