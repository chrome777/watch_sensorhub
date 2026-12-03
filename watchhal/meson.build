watchhal_ss = ss.source_set()

blood_glucose_ss = ss.source_set()
blood_pressure_ss = ss.source_set()
heart_ss = ss.source_set()
oxygen_ss = ss.source_set()
rr_ss = ss.source_set()
hrv_24h_ss = ss.source_set()
sensorhub_24h_ss = ss.source_set()

subdir('blood_glucose')
subdir('blood_pressure')
subdir('heart')
subdir('oxygen')
subdir('rr')
subdir('hrv_24h')
subdir('sensorhub_24h')

watchhal_ss.add_all(when: 'CONFIG_HR_ALGO',   if_true: heart_ss)
watchhal_ss.add_all(when: 'CONFIG_SPO2_ALGO', if_true: oxygen_ss)
watchhal_ss.add_all(when: 'CONFIG_VP_ALGO',   if_true: blood_pressure_ss)
watchhal_ss.add_all(when: 'CONFIG_BG_ALGO',   if_true: blood_glucose_ss)
watchhal_ss.add_all(when: 'CONFIG_RR_ALGO',   if_true: rr_ss)
watchhal_ss.add_all(when: 'CONFIG_HRV_ALGO',  if_true: hrv_24h_ss)
watchhal_ss.add_all(sensorhub_24h_ss)

src_ss.add_all(when: 'CONFIG_24H_MONITOR', if_true: watchhal_ss)
all_inc += include_directories(
  '.',
)
