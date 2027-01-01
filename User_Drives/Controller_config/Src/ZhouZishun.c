/* 包含头文件 ----------------------------------------------------------------*/
#include "../../User_Drives/Controller_config/ZhouZishun.h"
#include "bsp.h"
#if NAVI_KUST_RECEIVER
#include "kust_receiver.h"
#endif

/* 函数体 --------------------------------------------------------------------*/

/**
 * @brief 周子顺控制器配置
 * @note  该函数负责处理云台控制、发射机构控制和热量管理
 */
void ZhouZishun_Config(void) {

  //PICH轴控制
  static float pitch_angle = 0;
#if NAVI_KUST_RECEIVER
  if (virtual_user_remote.pitch > NDJ6_CENTER || virtual_user_remote.pitch < -NDJ6_CENTER)
#endif
    pitch_angle += 0.0005*(float)virtual_user_remote.pitch;
  pitch_angle = max_value(75.0f , pitch_angle);
#if NAVI_KUST_RECEIVER
  Kust_Control(pitch_angle);
#elif NAVI_KUST_BEACON
  DJI_Motor_Set_State(&PICH_GM6020, pitch_angle);
  TP_M2006.target = LW_M3508.target = RW_M3508.target = 0;
  TP_M2006.control_mode = LW_M3508.control_mode = RW_M3508.control_mode = OpenLoop_current;
  virtual_user_remote.yaw = 0;
#else
  DJI_Motor_Set_State(&PICH_GM6020,  pitch_angle);
  shoot_heat_reset(80,100,10);


  //模式控制
  static uint8_t shoot_mode = 0 ;

  if (shoot_mode == 0 || shoot_mode == 1) {
    if (time_counyer(10)) {
      DJI_Motor_Set_State(&TP_M2006,(float)(DJI_Motor_Get_Angle(&TP_M2006) + 81.91));
    }
    if (DJI_Motor_Get_Speed(&TP_M2006) > 50){
      shoot_mode = 1 ;
    }
  }

  if (shoot_mode == 1 && DJI_Motor_Get_Speed(&TP_M2006) < 5) {
    shoot_mode = 2 ;
  }

  if (shoot_mode == 2) {
    DJI_Motor_Set_State(&TP_M2006,(float)(DJI_Motor_Get_Angle(&TP_M2006) - 1152.0f));
    shoot_mode = 3 ;
  }

  //发射机构控制
  if (shoot_mode == 3) {
    static int16_t previous_feed;
    static uint32_t last_feed_ms, last_reverse_ms;
    static uint8_t feed_started, reverse_started;
    const int16_t feed = virtual_user_remote.ndj6_feed;
    // 回中、换挡、断联或直接反向时，撤销尚未走完的手动位置目标。
    if ((previous_feed > 0 && feed <= 0) || (previous_feed < 0 && feed >= 0)) {
      DJI_Motor_Set_State(&TP_M2006, DJI_Motor_Get_Angle(&TP_M2006));
    }
    previous_feed = feed;

    //连发
    if (virtual_user_remote.control_mode == 1 || virtual_user_remote.control_mode == 2){
      DJI_Motor_Set_State(&RW_M3508, 16000);
      DJI_Motor_Set_State(&LW_M3508, -16000);

      //全自动连发
      if (virtual_user_remote.control_mode == 2 && user_PC.shoot_delay != 0xFFFF && shoot_heat_control()) {
        if (virtual_user_remote.shoot_by_ai == 0) {
          virtual_user_remote.shoot_by_ai = 1 ;
        }
        if (virtual_user_remote.shoot_by_ai == 1 && user_delay(user_PC.shoot_delay) ) {
          DJI_Motor_Set_State(&TP_M2006,(float)(DJI_Motor_Get_Angle(&TP_M2006) - 1296.0f));
          virtual_user_remote.shoot_by_ai = 0 ;
        }
      }

      if (feed != 0 && virtual_user_remote.control_mode == NDJ6_MANUAL) {
        const uint32_t now = HAL_GetTick();
        const uint32_t interval = NDJ6_FeedIntervalMs(feed);
        if (feed < 0) {
          if (!reverse_started || now - last_reverse_ms >= interval) {
            DJI_Motor_Set_State(&TP_M2006, DJI_Motor_Get_Angle(&TP_M2006) + 1296.0f);
            last_reverse_ms = now;
            reverse_started = 1;
          }
        } else if (!feed_started || now - last_feed_ms >= interval) {
          if (shoot_heat_control()) {
            DJI_Motor_Set_State(&TP_M2006, DJI_Motor_Get_Angle(&TP_M2006) - 1296.0f);
            shoot_heat -= 10;  // 保持原手动挡的热量扣减
          }
          last_feed_ms = now;
          feed_started = 1;
        }
      } else if (virtual_user_remote.shoot_by_user == 1) {
        //发射频率计时
        if (user_time_counyer % 100 == 0 && shoot_heat_control() ) {
          DJI_Motor_Set_State(&TP_M2006,(float)(DJI_Motor_Get_Angle(&TP_M2006) - 1296.0f));
          shoot_heat -= 10 ;
        }
      }
      if (virtual_user_remote.custom_key[2] == 1) {
        if (user_time_counyer % 1000 == 0) {
          DJI_Motor_Set_State(&TP_M2006,(float)(DJI_Motor_Get_Angle(&TP_M2006) + 1296.0f));
        }
      }
    }

    if (virtual_user_remote.control_mode == 0){
      if (virtual_user_remote.shoot_by_user == 1 && virtual_user_remote.custom_key[2] == 1) {
        DJI_Motor_Set_State(&RW_M3508, 2000);
        DJI_Motor_Set_State(&LW_M3508, -2000);
        if (time_counyer(50)) {
          DJI_Motor_Set_State(&TP_M2006,(float)(DJI_Motor_Get_Angle(&TP_M2006) - 1296.0f));
        }
      }else {
        DJI_Motor_Set_State(&RW_M3508, 0);
        DJI_Motor_Set_State(&LW_M3508, 0);
      }
    }
  }

#endif
  DJI_Motor_Execute(&user_can_1);

  if (user_time_counyer % 2) {
    const NaviRemote remote = {
        virtual_user_remote.spin, virtual_user_remote.yaw,
        virtual_user_remote.chassis_x, virtual_user_remote.chassis_y
    };
    CAN_Send(&user_can_2, CAN_REMOTE_CONTROL_ID, (const uint8_t *)&remote, sizeof remote);
    virtual_user_remote.yaw = 0;
  }

#if !NAVI_KUST_RECEIVER && !NAVI_KUST_BEACON
  if (user_delay(49999)) {
    char angle_z[8] = {0};
    char angle_data_head[2] = { 0xEB , 0x90 };
    char angle_data_tail[2] = { 0x90 , 0xEB };
    angle_z[0] = angle_data_head[0];
    angle_z[1] = angle_data_head[1];
    const float inv_angle_z = user_HWT906_chassis.user_angle.angle_z;
    angle_z[2] = (uint8_t) ((*(uint32_t*)&inv_angle_z) >> 0);
    angle_z[3] = (uint8_t) ((*(uint32_t*)&inv_angle_z) >> 8);
    angle_z[4] = (uint8_t) ((*(uint32_t*)&inv_angle_z) >> 16);
    angle_z[5] = (uint8_t) ((*(uint32_t*)&inv_angle_z) >> 24);
    angle_z[6] = angle_data_tail[0];
    angle_z[7] = angle_data_tail[1];
    UART_Send(user_PC.user_uart, angle_z , 8);
  }
#endif
}
