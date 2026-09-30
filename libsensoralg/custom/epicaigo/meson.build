c = meson.get_compiler('c')

epicaigo_inc = include_directories(
  #os_platform.h
  'include',
)

subdir('platform')

if config_data.has('CONFIG_ALG_TWOTAP_DETECTION_EPICAIGO') and config_data.get('CONFIG_ALG_TWOTAP_DETECTION_EPICAIGO') == 1
  subdir('twotap')
  combined_dependencies += [twotap_epicaigo_dep]
endif

if config_data.has('CONFIG_ALG_FALL_DETECTION_EPICAIGO') and config_data.get('CONFIG_ALG_FALL_DETECTION_EPICAIGO') == 1
  subdir('fall_detection')
  combined_dependencies += [platform_epicaigo_dep, fall_detection_epicaigo_dep]
endif

if config_data.has('CONFIG_ALG_ACTIVITY_RECOGNIZER_EPICAIGO') and config_data.get('CONFIG_ALG_ACTIVITY_RECOGNIZER_EPICAIGO') == 1
  subdir('activity_recognizer')
  combined_dependencies += [platform_epicaigo_dep, activity_recognizer_epicaigo_dep]
endif
