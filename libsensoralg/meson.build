libsensoralg_ss = ss.source_set()

# watchone and watchTwo use same algo.
# watchOne master sascfg.bin need input libsensoralg_rom.json, algo code run on sram.
# watchTwo master sascfg.bin no need input libsensoralg_rom.json, algo code run on XIP.

sensoralg_dir_name = 'lib/' +  board.to_lower() +'_sensoralg_riscv'
libsensoralg_rom_inc  = include_directories(['include', '.'])

if board == 'WATCHTWO'
  #watchtwo NPU hard driver run swimming algo in sensorhub instead of algo
  #refer to sensorhub\libsensoralg\watchtwo\swimming_analysis
  subdir('watchtwo')
endif

accel_ss = ss.source_set()
heartrate_ss = ss.source_set()
step_ss = ss.source_set()
tilt_ss = ss.source_set()
als_ss = ss.source_set()
baro_ss = ss.source_set()
ps_ss = ss.source_set()
uv_ss = ss.source_set()
temp_ss = ss.source_set()
compass_ss = ss.source_set()
_3in1_ss = ss.source_set()
gesture_recognizer_ss = ss.source_set()
orientation_ss = ss.source_set()
wakeup_ss = ss.source_set()
sound_recognition_ss = ss.source_set()
handwashing_detection_ss = ss.source_set()
blood_glucose_ss = ss.source_set()
swimming_analysis_ss = ss.source_set()
blood_pressure_ss = ss.source_set()
elliptical_rowing_ss = ss.source_set()
vad_raw_ss = ss.source_set()

accel_ss.add(files(
  'sensor_accel_gyro_mag_api.c'
))

heartrate_ss.add(files(
  'sensor_heartrate_api.c'
))

step_ss.add(files(
  'common_step_counter_api.c'
))

tilt_ss.add(files(
  'sensor_tilt_api.c'
))

als_ss.add(files(
  'sensor_als_api.c'
))

baro_ss.add(files(
  'sensor_baro_api.c'
))

ps_ss.add(files(
  'sensor_ps_api.c'
))

uv_ss.add(files(
  'sensor_uv_api.c'
))

temp_ss.add(files(
  'sensor_temperature_api.c'
))

compass_ss.add(files(
  'sensor_compass_api.c'
))

_3in1_ss.add(files(
  'sensor_3in1_api.c'
))

gesture_recognizer_ss.add(files(
  'sensor_gesture_recognizer_api.c'
))

orientation_ss.add(files(
  'sensor_orientation_api.c'
))

wakeup_ss.add(files(
  'sensor_wakeup_api.c'
))

sound_recognition_ss.add(files(
  'sensor_sound_recognition_api.c'
))

handwashing_detection_ss.add(files(
  'sensor_handwashing_detection_api.c'
))

blood_glucose_ss.add(files(
  'sensor_blood_glucose_api.c'
))

swimming_analysis_ss.add(files(
  'sensor_swimming_analysis_api.c'
))

blood_pressure_ss.add(files(
  'sensor_blood_pressure_api.c'
))

elliptical_rowing_ss.add(files(
  'sensor_elliptical_rowing_api.c'
))

vad_raw_ss.add(files(
  'sensor_vad_raw_api.c'
))

libsensoralg_ss.add_all(when: 'CONFIG_ALG_ACCEL', if_true: accel_ss)
libsensoralg_ss.add_all(when: 'CONFIG_ALG_HEARTRATE', if_true: heartrate_ss)
libsensoralg_ss.add_all(when: 'CONFIG_ALG_STEP', if_true: step_ss)
libsensoralg_ss.add_all(when: 'CONFIG_ALG_TILT', if_true: tilt_ss)
libsensoralg_ss.add_all(when: 'CONFIG_ALG_ALS', if_true: als_ss)
libsensoralg_ss.add_all(when: 'CONFIG_ALG_BARO', if_true: baro_ss)
libsensoralg_ss.add_all(when: 'CONFIG_ALG_PS', if_true: ps_ss)
libsensoralg_ss.add_all(when: 'CONFIG_ALG_UV', if_true: uv_ss)
libsensoralg_ss.add_all(when: 'CONFIG_ALG_TEMP', if_true: temp_ss)
libsensoralg_ss.add_all(when: 'CONFIG_ALG_COMPASS', if_true: compass_ss)
libsensoralg_ss.add_all(when: 'CONFIG_ALG_3IN1', if_true: _3in1_ss)
libsensoralg_ss.add_all(when: 'CONFIG_ALG_GESTURE_RECONGIZER', if_true: gesture_recognizer_ss)
libsensoralg_ss.add_all(when: 'CONFIG_ALG_ORIENTATION', if_true: orientation_ss)
libsensoralg_ss.add_all(when: 'CONFIG_ALG_WAKEUP', if_true: wakeup_ss)
libsensoralg_ss.add_all(when: 'CONFIG_ALG_SOUND_RECOGNITION', if_true: sound_recognition_ss)
libsensoralg_ss.add_all(when: 'CONFIG_ALG_HANDWASHING_DETECTION', if_true: handwashing_detection_ss)
libsensoralg_ss.add_all(when: 'CONFIG_BG_ALGO', if_true: blood_glucose_ss)
libsensoralg_ss.add_all(when: 'CONFIG_ALG_SWIMMING_ANALYSIS', if_true: swimming_analysis_ss)
libsensoralg_ss.add_all(when: 'CONFIG_VP_ALGO', if_true: blood_pressure_ss)
libsensoralg_ss.add_all(when: 'CONFIG_ALG_ELLIPTICAL_ROWING', if_true: elliptical_rowing_ss)
libsensoralg_ss.add_all(when: 'CONFIG_VAD_SENSOR', if_true: vad_raw_ss)

subdir('custom')

if config_data.has('CONFIG_ALG_TWOTAP_DETECTION') and config_data.get('CONFIG_ALG_TWOTAP_DETECTION') == 1
  subdir('twotap')
endif

if config_data.has('CONFIG_ALG_FALL_DETECTION') and config_data.get('CONFIG_ALG_FALL_DETECTION') == 1
  subdir('fall_detection')
endif

if config_data.has('CONFIG_ALG_ACTIVITY_RECOGNIZER') and config_data.get('CONFIG_ALG_ACTIVITY_RECOGNIZER') == 1
  subdir('activity_recognizer')
endif

if config_data.has('CONFIG_ALG_SLEEP_INTEGRATION') and config_data.get('CONFIG_ALG_SLEEP_INTEGRATION') == 1
  subdir('sleep')
endif

libsensoralg_ss.add(files(
  'sensor_algo_api.c',
))

# (Meson requires an absolute path for find_library().)
# libsensoralg_rom.a
libsensoralg_rom = compiler_c.find_library('sensoralg_rom',
                                  dirs : meson.current_source_dir() / sensoralg_dir_name)

combined_dependencies += [libsensoralg_rom]

src_ss.add_all(libsensoralg_ss)
all_inc += include_directories(
  '.',
  'include',
)
