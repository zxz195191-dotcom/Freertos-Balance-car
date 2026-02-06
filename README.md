# Freertos-Balance-car
elf-balancing robot based on STM32F103 &amp; FreeRTOS. Features triple-loop PID control and DWT-based precision timing.
1. 问题背景 (Background)

在基于 STM32F103 + FreeRTOS 开发双轮平衡车的过程中，由于 MCU 硬件定时器（TIM）资源耗尽（2个用于编码器，1个用于 PWM，1个用于 OS 时基），无法分配独立的硬件定时器来保证控制环路的绝对周期。
2. 故障现象 (Issue Description)

    初始现象：车体在机械零点（Mechanical Equilibrium Point）附近存在高频振荡，疑似 PID 参数超调。

    尝试优化：为了平滑控制输出，在 PWM 输出级增加了 EMA（指数移动平均）滤波：
    C

    // 简单的低通滤波尝试
    pwm_out = pwm_out * 0.95f + new_calc * 0.05f;

    异常爆发：

        加入滤波代码后，虽然是对输出侧的操作，却导致输入侧的 MPU6050 角度解算直接发散（Drift），车体完全失控。

        尝试屏蔽串口调试数据以节省 CPU 算力，结果导致系统死机（逻辑卡死）。

3. 根因分析 (Root Cause Analysis)

经过深度排查，发现问题的核心在于 软件算法耗时与积分时间常数的不匹配：

    积分依赖性：角度解算（互补滤波/卡尔曼）和速度计算均涉及对时间 dt 的积分。代码中将 dt 硬编码为理论周期：
    C

    #define DT 0.005f // 假定任务周期严格为 5ms
    angle += gyro_data * DT;

    RTOS 的不确定性：STM32F103 在运行 FreeRTOS 时，加上 I2C 通信（OLED+MPU6050）和浮点运算，任务执行时间并不固定。

    蝴蝶效应：

        加入 EMA 滤波代码增加了 CPU 执行时间。

        虽然代码逻辑上只是简单的数学运算，但它改变了任务的实际唤醒周期（Jitter）。

        实际运行周期可能变成了 5.5ms 或 6ms，但算法依然按照 5ms 进行积分。

        结果：∫(Real_Time)=∫(Fixed_DT)。这个微小的误差经过高频累加，导致角度数据迅速漂移，最终系统发散。

4. 解决方案：引入 DWT 实现“绝对时间”积分 (Solution: Dynamic DT via DWT)

为了在不占用额外 TIM 外设的前提下获取纳秒级的时间精度，利用 Cortex-M3 内核自带的 DWT (Data Watchpoint and Trace) 计数器。

    原理：DWT 是内核级外设，提供一个随 CPU 主频递增的 32 位计数器，不依赖 RTOS 调度。

    实现：放弃固定 dt，在每次读取传感器数据的瞬间，记录 DWT 计数值，计算两次采样之间真实的 Δt，代入控制方程。

代码实现片段 (Code Snippet)
C

/* DWT 初始化配置 */
void DWT_Init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; // 开启TRACE功能
    DWT->CYCCNT = 0;                                // 清零计数器
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;            // 开启CYCCNT
}

/* 改进后的控制任务 */
void Task_Chassis_Control(void *argument) {
    static uint32_t last_tick = 0;
    uint32_t current_tick;
    float real_dt;

    DWT_Init(); // 确保 DWT 开启

    for(;;) {
        // 1. 获取当前精确的内核计数值
        current_tick = DWT->CYCCNT;
        
        // 2. 计算真实的 Delta Time (单位: 秒)
        // SystemCoreClock = 72000000 (72MHz)
        if(current_tick >= last_tick) {
             real_dt = (float)(current_tick - last_tick) / SystemCoreClock;
        } else {
             // 处理计数器溢出情况
             real_dt = (float)(UINT32_MAX - last_tick + current_tick + 1) / SystemCoreClock;
        }
        last_tick = current_tick;

        // 3. 容错处理 (避免调试暂停导致 dt 过大)
        if (real_dt > 0.02f) real_dt = 0.005f; 

        // 4. 将真实的 dt 传入算法
        // 之前是: Balance_Angle_Calc(gyro, 0.005f);
        // 现在是:
        Balance_Angle_Calc(gyro, real_dt); 
        Motor_Speed_Calc(encoder, real_dt);

        // ... PID 计算与电机输出 ...
        
        osDelay(5); // 这里的延时不再需要绝对精准，因为我们依赖的是 DWT 测量的真实间隔
    }
}

5. 最终效果 (Result)

    彻底消除了由于任务调度抖动导致的角度漂移。

    在静态平衡点，轮胎高频振荡现象消失，系统鲁棒性显著提升。

    成功实现了在有限硬件资源（STM32F103）下运行 RTOS + 复杂算法的精确控制。



   i thought the real time delay could help me solve the problem that the TIM was not encough i have used all the TIIM in the 103 ,but i still want to add the rtos ,so for dealing this i have learn that their's an founction called"绝对延时" because the way how do i calculate the angel(the data whitch comes from mpu6050)need no mistakes,only in this way can i figuer out the real angle,also the same aquire to the tire, i mean how to claculate the exzakt rpm,but the real time delay didn't make "绝对延时" come true ,and i have waste lots of times to figuer out "why i just try to add a single fouction that use the stretagece in EMA that made my （机械零点）《翻译下 我不知道咋写》changed, " 我还是用中文吧 快很多 就是我的问题是 最开始发现车子在平衡点的时候 轮胎会一直来回振动 就像是pid参数没有调整好 反复超调一样 于是在pid调节浪费不少时间没有结果之后 我就试着看看加上滤波能不能有帮助 就一个当前速度取0.95 新的取得0.05然后求和 当然这两个参数也试过不少数据 发现很诡异的是 明明就这一句话 车子就直接失控了 之前计算出来的角度是没啥大问题的 虽然数据很抖动（vofa上的折线图显示串口输出的角度一直在“跳变” 所以我也试过给角度添加ema）但是我开始以为是6050数据太脏了 但是明明上面的操作（添加ema）是对pwm输出进行的操作 结果最后反而让角度跑飞了 我以为是103吃不消跑实时操作系统的基础上加上串口 i2c的oled&6050 还有rpm angle_tire angle_6050等数据的计算 于是我就把串口数据注释了 然后 本来加上pwm_ema导致了角度计算出错 在注释串口之后 代码直接卡死了 我当时真的不知道怎么做了 后面重新看了一遍计算角度（因为最开始出问题的地方是6050）的逻辑 让我发现了问题所在 虽然pwm和angle_6050看起来一点关系都没有 一个是tb6612的电压输出 还有一个是直接从6050的寄存器采集的数据 但是这两个都有一个很有意思的变量用于计算 DT 也就是 我对6050采集到的数据进行积分依赖于准确的5ms周期采样 同理 计算轮胎的瞬时数据的时候 本质也都是在利用编码器脉冲的变化量 两次采集的时间间隔不一样 但是我计算的方程里面的DT是被我定死成5ms的（#define DT 5）而rtos对于时序操作的要求非常高 我增加的那一句小小的pwm_ema造成的采集时间的误差 经过angle_6050积分不断放大 就直接让数据跑飞了 然后为了解决这个问题 最开始的想法是使用定时器终端 硬件延时是绝对的 可是之前就遇到的TIM不够用（encoder*2 pwm*1 rtos&1）所以我就像走一步险棋 直接用单片机的systick 在中断回调里面加上一个信号的传递 用这个型号作为rtos 关于小车底盘任务的计算条件 不过直接跑的比之前还要崩 然后  我又了解到了单片机还有个dwt 利用这个外部计时 每次采集的时候 顺带把dwt的结果也给记录 然后cpu有时间的时候（就是之前那个定时器传递信号的时候）跑过来把数据全都拿走 利用dwt的实际时间 把计算的方程里面的DT替换成计数器得到的实际数值差异 算出来了准确的角度 小车在平衡位置的时候 轮胎振动的问题就被解决了 要求：首先整理我遇到的问题 特别是把困惑先说 然后解决办法 把记录整理的好看懂一点 然后再说翻译的事（我想把这些记录到git里面 以后求职的时候可以展示出来 是不是带上一些代码片段会更好 然后整理格式 粘贴完不会乱的那种）
