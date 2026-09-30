PAH8112_ss = ss.source_set()

subdir('verify')

PAH8112_ss.add_all(verify_ss)

PAH8112_ss.add(files(
  'pah_8112_internal.c',
  'pah_comm_i2c.c',
  'pah_driver_8112.c',
  'pah_driver_8112_reg_array.c',
))
