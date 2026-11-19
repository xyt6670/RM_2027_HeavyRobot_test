// Reuse the UART/HAL fixture and independent DBUS frame packer.
#define main unused_remote_test_entry
#include "test_remote.cpp"
#undef main
#include "control_chassis.h"

uint8_t CAN1_0x1fe_Tx_Data[8],CAN1_0x1ff_Tx_Data[8],CAN1_0x200_Tx_Data[8];
uint8_t CAN1_0x2fe_Tx_Data[8],CAN1_0x2ff_Tx_Data[8];
uint8_t CAN2_0x1fe_Tx_Data[8],CAN2_0x1ff_Tx_Data[8],CAN2_0x200_Tx_Data[8];
uint8_t CAN2_0x2fe_Tx_Data[8],CAN2_0x2ff_Tx_Data[8],CAN2_0x3fe_Tx_Data[8],CAN2_0x4fe_Tx_Data[8];

static void wheel_feedback(unsigned index,int16_t rpm=0,uint32_t dlc=8,uint32_t ide=CAN_ID_STD)
{
    Struct_CAN_Rx_Buffer f={};f.Header.StdId=0x201U+index;f.Header.DLC=dlc;f.Header.IDE=ide;
    f.Data[0]=0x18;f.Data[1]=0x00; // First encoder > half a revolution.
    f.Data[2]=(uint16_t)rpm>>8;f.Data[3]=(uint8_t)rpm;f.Data[6]=25;
    routed_callback(&f);
}
static void wheels(unsigned mask=15)
{ for(unsigned i=0;i<4;++i) if(mask&(1U<<i)) wheel_feedback(i); }
static void step(unsigned time,uint16_t ch2=1024,uint16_t ch3=1024,uint8_t sw=1,unsigned mask=15)
{
    now_ms=time;wheels(mask);
    uint8_t b[18];frame(b,1024,1024,ch2,ch3,sw,3);inject(b,18,time);
    unsigned before=sent.size();App_Robot_Poll(time);
    CHECK(sent.size()==before+1 && sent.back().id==0x200 && sent.back().length==8);
}
static int16_t current_word(unsigned wheel)
{ const Sent &s=sent.back();return (int16_t)(((uint16_t)s.bytes[2*wheel]<<8)|s.bytes[2*wheel+1]); }
static void zero_frame()
{ for(unsigned i=0;i<4;++i) CHECK(current_word(i)==0); }

static void test_kinematics_and_device()
{
    float w[4];Chassis_InverseKinematics(0.15f,0,0.15f,w);
    for(unsigned i=0;i<4;++i) CHECK(std::fabs(w[i]-1.0f)<1e-6f);
    Chassis_InverseKinematics(0,0.15f,0.15f,w);
    CHECK(w[0]==1 && w[1]==-1 && w[2]==-1 && w[3]==1);
    Chassis_InverseKinematics(0.15f,0.15f,0.15f,w);
    CHECK(w[0]==2 && w[1]==0 && w[2]==0 && w[3]==2);
    Chassis_InverseKinematics(1,1,0,w);for(unsigned i=0;i<4;++i) CHECK(w[i]==0);
    Chassis_InverseKinematics(NAN,1,1,w);for(unsigned i=0;i<4;++i) CHECK(w[i]==0);

    Class_Motor_DJI_C620 m;
    m.PID_Omega.Init(3,.1f,0,0,.5f,2,.002f);
    m.Init(&hcan1,Motor_DJI_ID_0x201,Motor_DJI_Control_Method_OMEGA,3591.0f/187.0f,Motor_DJI_Power_Limit_Status_DISABLE,2);
    Struct_Motor_DJI_C620_Feedback f;m.GetSnapshot(f);CHECK(!f.has_feedback);
    uint8_t b[8]={0x18,0x00,0x07,0x80,0x03,0x33,25,0};
    now_ms=42;m.CAN_RxCpltCallback(b);m.GetSnapshot(f);
    CHECK(f.has_feedback && f.last_rx_ms==42 && f.data.Total_Round==0);
    CHECK(std::fabs(f.data.Now_Omega-1920.0f*2.0f*PI/60.0f/(3591.0f/187.0f))<1e-5f);
    CHECK(std::fabs(f.data.Now_Current-0.99976f)<.001f);
    fake_primask=1;m.GetSnapshot(f);CHECK(fake_primask==1);fake_primask=0;
    b[0]=0xff;now_ms=50;m.CAN_RxCpltCallback(b);m.GetSnapshot(f);CHECK(f.last_rx_ms==42);
    m.Set_Target_Omega(100);m.TIM_Calculate_PeriodElapsedCallback();
    CHECK(((uint16_t)CAN1_0x200_Tx_Data[0]<<8|CAN1_0x200_Tx_Data[1])==1638);
    m.Stop();CHECK(m.PID_Omega.Get_Out()==0 && m.PID_Omega.Get_Integral_Error()==0);
    CHECK(CAN1_0x200_Tx_Data[0]==0 && CAN1_0x200_Tx_Data[1]==0);
}

static void test_chassis_app()
{
    sent.clear();now_ms=0;App_Init();
    CHECK(sent.empty());
    // No feedback and switch up cannot start.
    step(2,1024,1684,1,0);zero_frame();CHECK(Chassis_GetState().feedback_missing_mask==15);
    step(4,1024,1024,2);zero_frame();CHECK(Chassis_GetState().ready && !Chassis_GetState().fault_latched);
    step(6,1024,1684);
    CHECK(Chassis_GetState().running && current_word(0)<0 && current_word(1)>0 && current_word(2)<0 && current_word(3)>0);
    CHECK(std::fabs(Chassis_GetState().vx_m_s-.0006f)<1e-7f);
    step(8,1024,1024,3);zero_frame(); // Middle is zero current, not active braking.
    step(10,364,1024);CHECK(current_word(0)<0 && current_word(1)<0 && current_word(2)>0 && current_word(3)>0);
    for(unsigned t=12;t<=1200;t+=2) step(t,364,1684);
    const Chassis_State &s=Chassis_GetState();
    CHECK(std::sqrt(s.vx_m_s*s.vx_m_s+s.vy_m_s*s.vy_m_s)<=APP_CHASSIS_SPEED_MAX_M_S+1e-5f);
    for(unsigned i=0;i<4;++i) CHECK(std::abs((int)current_word(i))<=1638);
    // Just one stale wheel shuts down all four; healthy feedback alone cannot restart.
    for(unsigned t=1202;t<=1300;t+=2) step(t,1024,1684,1,7);
    zero_frame();CHECK(Chassis_GetState().feedback_missing_mask==8 && Chassis_GetState().fault_latched);
    step(1302,1024,1684);zero_frame();
    step(1304,1024,1024,2);step(1306,1024,1684);CHECK(Chassis_GetState().running);
    // DR16 dropout and reconnect while up remains stopped.
    now_ms=1406;wheels();App_Robot_Poll(now_ms);zero_frame();
    step(1408,1024,1684);zero_frame();
    step(1410,1024,1024,2);step(1412,1024,1684);CHECK(Chassis_GetState().running);
    can_result=HAL_BUSY;step(1414,1024,1684);CHECK(Chassis_GetState().fault_latched && !Chassis_GetState().running);
    can_result=HAL_OK;step(1416,1024,1684);zero_frame();
    step(1418,1024,1024,2);step(1420,1024,1684);CHECK(Chassis_GetState().running);
    for(const Sent &p:sent) CHECK(p.id==0x200 && p.length==8); // No DM or other DJI group commands.
    // Invalid frames cannot update freshness, including remote frames routed by wrong ID.
    now_ms=1520;for(unsigned i=0;i<4;++i) wheel_feedback(i,0,7);
    uint8_t b[18];frame(b,1024,1024,1024,1684);inject(b,18,1520);App_Robot_Poll(now_ms);
    zero_frame();CHECK(Chassis_GetState().feedback_missing_mask==15);
    step(1522,1024,1024,2);
    now_ms=1524;wheels();Chassis_Command bad={NAN,0,1,0};Chassis_Update(bad,now_ms,.002f);
    zero_frame();CHECK(Chassis_GetState().fault_latched);
    step(1526,1024,1024,2);
    // Unsigned timestamp wraparound remains fresh.
    now_ms=UINT32_MAX-10;wheels();now_ms=2;
    Chassis_Command cmd={.1f,0,1,0};Chassis_Update(cmd,now_ms,.002f);
    CHECK(Chassis_GetState().running && Chassis_GetState().feedback_missing_mask==0);
}

int main()
{
    test_kinematics_and_device();test_chassis_app();
    std::printf("PASS: %u checks; chassis kinematics, C620 decode/PID, App/DR16, stop/rearm and single-frame ownership; mock hardware.\n",checks);
    return 0;
}
