/*
 *
 */
/* epic的board原理图: shub的芯片没有连接下面sensor的中断引脚。不能配置成
   //sasos_gpio_init(BARO_SENSOR_GPIO_INT1, GPIO_IN_PU);
   als的int引脚
   Uv的int引脚
   _3IN1的int引脚

   比如als的int引脚在ASR的evb上接的gpio，我们的代码没有区分。配置这个shub的gpio为输入。
   查epi的原理图。shub的这个gpio接的是lcd 的reset，
   那么lcd reset的pin的变化就会变成shub的中断输入了。
   其实软件上没有当中断用。正常是中断的pin，可能软件会清空的。
   所以shub看到gpio中断不停来的问题。一般是gpio 的pin配置错误了。查原理图。

   dump信息：
   7_1_MCU_SYS_WDT_IRQn, Shub PC: 0x90028b8e, mtval:0
   Mcause:0x80000027, cur_instr:0x7110, watchdog_mcu_sys_irq_handler, 37

   User_IRQn_Type
   AON_GPIO_IRQn, 0x80000027表示这个中断一直来，
   shub芯片一直忙中断了，无法喂狗。
   原因就是epi的ALS，把lcd_reset的输出脚配置成了中断 gpioin

   中断不停来的bug，case
   1. 曾经一个sensor的中断gpio写错了，lcd还是touch的gpio给配置到shub里来了
      shub和mcu共享的gpio的配置。mcu管的外设不希望shub去配置。错误配置了
   2. als这次的问题
   3. 气压计两个供处理不太一样。气压计默认上电就工作。来中断。中断没有初始化配置好。会有问题。
      其他sensor大多数是上电不来中断的。每个sensor查手册要注意
 */
/*
    手表有sensor的设备有光感，心率，gsensor，uv sensor等。
    每个sensor类型支持一供，二供，三供。
    不同客户的板子的原理图也不同:
    case1：sensor的中断引脚有的不接芯片的gpio，也就是芯片不需要不听这个sensor的中断，
    芯片不需要配置这个中断gpio为输入模式。
    case2：sensor中断引脚有接在芯片的gpio，
    软件也是需要使能中断的功能的，芯片需要配置这个中断gpio为输入模式。
    case3， sensor中断引脚有接在芯片的gpio，但是软件不需要使能中断的功能的，
    软件采用polling机制读sensor数据，sensor_device的结构体中有sensor_info，
    sensor_info需要设计gpio_mtp_info。 不同客户不同供的设备都有一个board_config.h
    使用#define定义gpio的特性。
 */

/*
   shub特别的忙了。watchdog还可以跑。
   比如rpc call已经挂失了。
   mcu都可以busy的时候人工发起一次assert抓stack现场。
   如果mcu 被assert了。而shub其实自己没有死。
   是不是那个gpio pin被mcu写了，
   会触发shub发起人工assert？


   rpc call挂死。
   shub要么就是case1 等哪个锁，搞成了死循环了，
   case2 或者mutext等成了死循环了。
   case3 gpio中断不停的来，最好把中断号带出来。cr5的du文件打印上下文切换就打印中断id号，mcu往shub发不动了。
   case4 shub读mcu的psram的地址。mcu发消息的地方没有声明要让mcu wakelock保持唤醒状态，如果这个case，shub hang，os的信息能看得出啥么？
       ap_vote_shub_wake
       process_data_with_shub_awake
   case5 如果los_swtmr.c的cb调用了下面的rpc请求，局部变量都是dtcm空间，不能传指针给 in_vec，只能用自定义的结构体的数据填入rpc request, 不然shub访问dtcm读数据会挂死


   task.h 可以看task
   shell可以发起assert看task
   dump的是整个mcu sys sram 512K空间，因为手表shub的log是通过vcom shmem发送给mcu的，shmem的空间是0x21000000 ~ 0x21001000，所以可以通过shmem看到shub log
   0x21000000 ~ 0x21001000中间的为有效log
 */

/*
 * mcu发起rpc call，最好reply回来的结构体是简单的。不要带一个shub的sram的地址
   如果因为mcu访问shub的sram地址是需要保持唤醒shub的。需要使用下面的接口process_data_with_shub_awake
   sas_rpc.c
   int process_data_with_shub_awake(process_shub_data_callback_t callback,
    void *data, size_t size, void *arg)
   {
    static int wake_cnt;
    uint32_t int_save;

    int_save = LOS_IntLock();
    if (wake_cnt == 0) {
        ap_vote_shub_wake(AP_VOTE_SHUB_HANDLE_DATA);
    }
    wake_cnt++;
    LOS_IntRestore(int_save);

    int rc = callback(data, size, arg);

    int_save = LOS_IntLock();
    wake_cnt--;
    if (wake_cnt == 0) {
        ap_vote_shub_sleep(AP_VOTE_SHUB_HANDLE_DATA);
    }
    LOS_IntRestore(int_save);

    return rc;
   }

 */
/*
 * sensorhub_rpc_client.c
 *
 * tip1:
 * in_vec 和out_vec的空间都是mcu预先创建的。它可以是stack地址，psram的。
 * 1.  invec里可以传指针的数组空间，size大于1024，就有指针传递input data了：
 * 1.1 mcu的普通的线程调用RPC call， 栈的空间是psram。 shub 那头收到了request的消息的in_vec， 是一定要访问其中的第一个字节读出functionid，也就是channel id。
 *     在mcu发起rpc call的整个环节中，如果invec base用到了psram指针传input data，就需要让mcu不能睡眠，保证psram不下电。
 *     这样shub server端收到rpc 请求。在request handler中读fuctionid就能读到mcu的psram 了。


 * out_vec空间内容被访问的是mcu，而不是shub。mcu被shub打醒后，mcu就能直接访问mcu自己的psram。
 *
 * mcu访问自己的内存是不用刷cache代码。shub如果直接访问mcu的内存，是要刷cache的，耗费时间。
 * 所以不会设计让那shub去读mcu的in_vec和out_vec的空间写，这都是mcu自己做。
 *
 * tip2:
 * out_vec[]不是必须的。out_vec[]是给client端rpc call返回后reply handler使用的，即把rpc调用返回的结果从reply中取出，写到输出参数里
 * out_vec[]里的都是输出参数，传的是指针，要往里面填数据，要知道大小，所以.len不能为0
 * func_ret是rpc_server_demo.c里注册的rpc_shub_request_handler, 收方的逻辑成功失败状态，要返回给发方的返回值，不是rpc的消息rpc_ret.
 *
 * pfunc_out_buf和pfunc_out_size所在的空间可以是栈空间，如果data很多，也可以是malloc，如果malloc，rpc_call结束后需要free。
 * rpc_call是阻塞着，直到rpc_server_demo.c里注册的rpc_shub_request_handler执行完才会退出。
 * -------------------------------------------------------------------------------------------
 * mcu侧 rpc call
 * -------------------------------------------------------------------------------------------
 * 比如wear check是定时器到了触发的调用，被timer call回调的。rpc call 里的指针空间不可以是stack， timer的stack是dtcm，芯片不支持shub 访问AP的dtcm空间。
 * rpc request可以是statck，只有mcu 的 rpc reply才会访问rpc request的空间，mcu可以访问到request。 但request里的指针都不可以是dtcm的空间。
 * los_swtmr.c OsSwtmrTaskCreate启动的线程，栈放在dtcm中，因为ap睡眠后，dtcm，不会下电。需要保持的数据和唤醒ap的代码。都放在dtcm（256K）。
 * 所以所有定时d 回调函数中, 比如局部变量，产生的栈空间都是dtcm的空间。
 * 如果los_swtmr.c的cb调用了下面的rpc请求，局部变量都是dtcm空间，不能传指针给 in_vec，只能用自定义的结构体的数据填入rpc request
 * 现在临时的解决办法，是勇全局变量代替，局部变量解决dtcm的问题。
 *
 * tip3:
 * rpc call 不能在中断里调用。它需要用thread id去set flag，跟踪rpc call是不是做完了。
 */

/*
 * SASOS i2c
 * SR_BED:
 * Bus Error Detected:
 * <p>0 = No error detected.
 * <p>1 = The TWSI sets this bit when it detects one of the following error conditions:
 * <p>As a master transmitter, no ACK was detected on the interface after a byte was sent. [shub是主发送i2c给senosr从设备，没收到sensor的NACK]
 * <p>As a slave receiver, the TWSI generates a NAK pulse. 、
   I2C_ISR_AF （Acknowledge Failure，ACK 失败）

   位置：I2C_ISR 寄存器的 AF 位（某些芯片叫 NACKF，Not Acknowledge Flag）。

   触发条件：
   主机在发送数据（写模式）或地址后，从机没有发送 ACK（也就是 SDA 没有拉低）。

   这种情况常见于：
   总线上 没有设备 响应该地址。
   从机设备忙，没有应答。
   主机发送的数据不被从机接受，从机主动 NACK。

   处理方式：
   确认是 地址没应答还是数据阶段 NACK。
   读取 ISR 清标志（有的芯片写 1 清除）。
   终止传输（比如发送 STOP）。
   上报错误给上层。
   例：
   如果主机向地址 0x50 发 START + Addr，结果 AF=1，说明总线上没有设备回应这个地址。
 */
/*
 * SR bit16
 * TXE :
 * Transmit FIFO Empty (Used in FIFO mode)
 * <p>0 = Transmit FIFO is NOT empty 没有发完, -> 应该对应CR_TB=1, 请求传输/接收一个字节
 * <p>1 = Transmit FIFO is empty 发完了，可以发下一帧数据。-> 应该对应CR_TB=0, 硬件清零，表示这个字节已经发送/接收完成。
   软件可以轮询这个位来判断传输是否完成。
 */

/*
   TWSI_CR的Bit3
   CR_TB： Transfer Byte:
   <p>Used to send or receive a byte on the TWSI bus:TX
   <p>0 = Cleared by TWSI when the byte is sent/received. 硬件清零，表示这个字节已经发送/接收完成。 TX可以发下一个字节
   <p>1 = Send/receive a byte. 请求传输/接收一个字节. 软件可以轮询这个位为0，来判断传输是否完成。
   <p>The <var Product Number> can monitor this bit to determine when the byte transfer has completed.
   In master or slave mode, after each byte transfer including acknowledge pulse,
   the TWSI holds the SCL line low (inserting wait states) until TB is set.

   (readl(pdev->reg + TWSI_CR) & CR_TB

   CR_TB: Transfer Byte (TB) 的描述，
   其实是 I²C/TWSI 控制寄存器里的“传输完成标志”，
   对应的是 状态寄存器 (SR) 里的 TXE 或 RXNE 那类标志位

   CR: Transfer Byte (简称 TB)
   1 = 请求传输/接收一个字节。
   0 = 硬件清零，表示这个字节已经发送/接收完成。
   在完成一个字节传输（包括 ACK 位）后，TWSI 会拉低 SCL，直到 TB 置位。
   软件可以轮询这个位来判断传输是否完成。

   CR的TB 位对应的功能，实际上就是 字节传输完成标志，在状态寄存器SR里体现为：


   所以CR.TB 对应 SR 的TXE/RXNE 这一类的传输完成状态位，也就是 字节传输完成标志。
 */

/*----------------------------------------*/
mcu_rpc_tips();
/*----------------------------------------*/
/*
 * ap_rpc_client_channel_sensorhub.c
 *
 * Note:
 * data里是一个结构体。如果结构体中存在指针类型。这个比如一个音频数据，它就是malloc 的mcu psram的空间。
 * shub拿到了rpc请求会来访问mcu psram取音频的，所以这个音频的rpc call全函数前后要加静止mcu睡眠的函数。
 * 保证mcu不可以睡眠。
 * 这个不会在底层统一加。因为底层都加了。mcu就都不睡了。所以要具体问题具体分析：
 *
 * 1. 只有data中有指针，指到了mcu的psram的，才需要这个rpc cal的全过程不让mcu 睡。
 *    且这个psram的空间要加刷cache操作, mcu是使能了 cache， 调用者需要将 data 中传地址的字段进行 invalidate_cache 操作
 *    eg: ap_rpc_send_sensor_low_power_test_info()
 *
 *        1. mcu侧： [cpu写数据]
 *           ap_rpc_client_channel_sensohub.c, ap_rpc_call_sensorhub_func()
 *
 *        比如data中有指针，指到了mcu的psram的，才需要这个rpc cal的全过程不让mcu 睡。
 *        且这个psram的空间要加刷cache操作, mcu是使能了 cache， 调用者需要将 data 中传地址的字段进行 invalidate_dcache_range 操作。
 *
 *        1.1 mcu_ap_wakelock_on(MCU_AP_USER_SHUB); // 通知mcu不睡了
 *        // cache操作，cpu写数据到cache，mcu要数据通过ipc通知shub去读。
 *        1.2 clean_dcache_range((void *)data->audio_stream_ptr, audio_stream_len); //从cache刷入内存， [cpu写数据 clean]
 *        1.3 ap_rpc_send_audio(audio_fuction_id, data, data_size); *
 *        1.4 mcu_ap_wakelock_off(MCU_AP_USER_SHUB); // 通知mcu可以睡了
 *
 *        2. shub侧： [cpu读数据]
 *        shub收到了mcu发过来的rpc中有data指针的数据；
 *        invalidate_dcache_range((void *)pdata, datasize); //强制cpu从内存中读出数据， [cpu读数据 invalidate]

 *
 * 2. data中没有指针。只要u32这样的变量，或者即使是指针用的是sram的空间(这个情况应该不会有，sram空间不够，只会给个别几个地方用)。
 *    vcom会把变量中的数据都copy到shub的sram中，mcu可以睡下去。
 *
 * size:  data的结构体总空间有要求， size< 1024字节, 不让vcom底层会加测出超长报错。
 *
 */
//void ap_rpc_call_sensorhub_func(uint32_t func_id, void *data, size_t size)
/*
   sensor_item_exec_callback

   thread_project_config.h 看task的级别和名字
 */

void wash_hand_tips(void);

/* 设置/手势有洗手检测的开关， 如果打开功能， 会有两个订阅，
 * 如果nvm使能了洗手，开机就acc订阅洗手动作算法，因为这个订阅，每次ACC数据都会多增加一类algo的计算
 * 1. gsensor的acc数据上报到sensor_run_loop线程，再转到了sensorhub_algo_task这线程计算洗手动作.
 *    如果确立了，sensorhub_algo_task通过rpc call回调通知mcu，ui还不显示。但是mcu知道洗手预判开始了。
 * 2. 如果洗手预判开始了，mcu打开audio loop录音一段5000个字节到到psram的buffer，
 * 3. mcu通过request的rpc call，把psram的地址作为参数传到shub，shub访问psram的内存， copy到alloc的shub的内存中。
 * 4. 然后发event给一个sensorhub_algo_task的task做计算。如果sensorhub_algo_task的计算结果是水流动的声音，rpc call回调通知mcu。
 *    shub计算wash algo的时间是5000个字节花费了1s，ui正在显示洗手的界面，这1s花费在shub的芯片里，mcu的js app线程或者audio_loop线程是不会堵住的。
      ui的洗手上来事情。稍微延迟1s没有大影响。
 * 5. mcu的ui显示洗手开始的界面，倒计时显示 20,19...
 * 6. 同时gsensor的acc数据还在上报到sensor_run_loop线程，，再转到了sensorhub_algo_task，计算algo，监测计算洗手动作，如果停止了，rpc call回调通知mcu，
 * 7. ui显示洗手停止。
 *
 * 注意： 
 *    normal模式走入关机/重启，或者normal走入持久模式watch_lite，
 *    mcu都会发出rpc_call给shub， 消息是SENSORHUB_RPC_EXEC_SHUTDOWN,
 *    shub会release all，去掉每个订阅。且删除每个订阅的callback函数。所以shub就算有事件要通过sensorhub_task去回调。根据type去查cb_list是空也调用不了，就干净了。
 *    不会照成mcu被shub回调，而写了一个写了不存在的的地址。
 *
 * 所以所有的algo都必须走sensorhub_algo_task线程的框架，才能在退订阅的时候彻底阻止callback给mcu
 * 洗手algo要装入algo的init， process，cleanup的框架中。
 * algo的init是分配了heap空间。替代malloc的空间。
 * algo的cleanup是free掉heap空间。

   sensorhub_rpc_response.c
   mcu board_config.c, 56453的topic
 
 */
