c = meson.get_compiler('c')

if config_data.has('CONFIG_ALG_SWIMMING_ANALYSIS_IN_SHUB') and config_data.get('CONFIG_ALG_SWIMMING_ANALYSIS_IN_SHUB') == 1
  subdir('swimming_analysis')
  combined_dependencies += [swimming_analysis_dep]
endif

