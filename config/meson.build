#libhr,libstatichr,,libspo2,librri,libsdnn,librr,libvp: are defined in algo' parent dir'a meson

# for count total size of algo test, input by compile parameter
use_hr_algo = meson.get_compiler('c').get_define('USE_ALGO')
if use_hr_algo == 'ALL'
  cfi_flags += '-DCONFIG_HR_ALGO'
  cfi_flags += '-DCONFIG_SPO2_ALGO'
  cfi_flags += '-DCONFIG_VP_ALGO'
  cfi_flags += '-DCONFIG_SDNN_ALGO'
  cfi_flags += '-DCONFIG_RRI_ALGO'
  cfi_flags += '-DCONFIG_RR_ALGO'
  config_data.set('CONFIG_ALG_HEARTRATE', 1)
else
  use_algo_list = []
  if use_hr_algo != ''
#
#   如果使用make编译的话，以make传入参数为准，先将config.mak默认的配置取消。
#
    if '-DCONFIG_HR_ALGO' in cfi_flags
      cfi_flags += '-UCONFIG_HR_ALGO'
    endif
    if '-DCONFIG_SPO2_ALGO' in cfi_flags
      cfi_flags += '-UCONFIG_SPO2_ALGO'
    endif
    if '-DCONFIG_VP_ALGO' in cfi_flags
      cfi_flags += '-UCONFIG_VP_ALGO'
    endif
    if '-DCONFIG_SDNN_ALGO' in cfi_flags
      cfi_flags += '-UCONFIG_SDNN_ALGO'
    endif
    if '-DCONFIG_RRI_ALGO' in cfi_flags
      cfi_flags += '-UCONFIG_RRI_ALGO'
    endif
    if '-DCONFIG_RR_ALGO' in cfi_flags
      cfi_flags += '-UCONFIG_RR_ALGO'
    endif

    use_algo_list = use_hr_algo.split('_')
    foreach algo : use_algo_list
      if algo == 'HR'
        cfi_flags += '-DCONFIG_HR_ALGO'
        config_data.set('CONFIG_ALG_HEARTRATE', 1)
      elif algo == 'SPO2'
        cfi_flags += '-DCONFIG_SPO2_ALGO'
        config_data.set('CONFIG_ALG_HEARTRATE', 1)
      elif algo == 'VP'
        cfi_flags += '-DCONFIG_VP_ALGO'
        config_data.set('CONFIG_ALG_HEARTRATE', 1)
      elif algo == 'SDNN'
        cfi_flags += '-DCONFIG_SDNN_ALGO'
        config_data.set('CONFIG_ALG_HEARTRATE', 1)
      elif algo == 'RRI'
        cfi_flags += '-DCONFIG_RRI_ALGO'
        config_data.set('CONFIG_ALG_HEARTRATE', 1)
      elif algo == 'RR'
        cfi_flags += '-DCONFIG_RR_ALGO'
        config_data.set('CONFIG_ALG_HEARTRATE', 1)
      endif
    endforeach
  else
#
#    不使用make编译，解析config.mak配置
#
    if '-DCONFIG_HR_ALGO' in cfi_flags
      config_data.set('CONFIG_ALG_HEARTRATE', 1)
    endif
    if '-DCONFIG_SPO2_ALGO' in cfi_flags
      config_data.set('CONFIG_ALG_HEARTRATE', 1)
    endif
    if '-DCONFIG_VP_ALGO' in cfi_flags
      config_data.set('CONFIG_ALG_HEARTRATE', 1)
    endif
    if '-DCONFIG_SDNN_ALGO' in cfi_flags
      config_data.set('CONFIG_ALG_HEARTRATE', 1)
    endif
    if '-DCONFIG_RRI_ALGO' in cfi_flags
      config_data.set('CONFIG_ALG_HEARTRATE', 1)
    endif
    if '-DCONFIG_RR_ALGO' in cfi_flags
      config_data.set('CONFIG_ALG_HEARTRATE', 1)
    endif
  endif
endif

if config_data.has('CONFIG_ALG_HEARTRATE') and config_data.get('CONFIG_ALG_HEARTRATE') == 1
  cfi_flags += '-DALGO_SUPPORT_HEARTRATE_FUNC'
endif