#include "../avatar_m_velocity.h"
#include "../avatar_m_pdo.h"

#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#x); return EXIT_FAILURE; } } while (0)
#define PI 3.14159265358979323846

int main(void)
{
    AvatarMPositionScale axis;
    CHECK(avatar_m_position_scale_default(&axis,51.0));
    /* Hypothetical bench calibration only: 1 command unit/RPM,
     * 10 feedback units/RPM. Not a verified hardware configuration. */
    AvatarMVelocityScale speed={1.0,10.0,3000,30000};
    CHECK(avatar_m_velocity_scale_valid(&axis,&speed));
    double qdot=600.0*2.0*PI/(60.0*51.0);
    int32_t raw=0;
    double measured=0;
    CHECK(avatar_m_joint_rad_s_to_speed_units(&axis,&speed,qdot,&raw) && raw==600);
    CHECK(avatar_m_speed_units_to_joint_rad_s(&axis,&speed,6000,&measured) &&
          fabs(measured-qdot)<1e-12);
    CHECK(avatar_m_joint_rad_s_to_speed_units(&axis,&speed,-qdot,&raw) && raw==-600);
    CHECK(avatar_m_speed_units_to_joint_rad_s(&axis,&speed,-6000,&measured) &&
          fabs(measured+qdot)<1e-12);
    puts("Independent command and feedback scaling: PASS");

    axis.direction=-1;
    axis.zero_offset_units=1234567;
    CHECK(avatar_m_joint_rad_s_to_speed_units(&axis,&speed,qdot,&raw) && raw==-600);
    CHECK(avatar_m_speed_units_to_joint_rad_s(&axis,&speed,-6000,&measured) &&
          fabs(measured-qdot)<1e-12);
    CHECK(avatar_m_joint_rad_s_to_speed_units(&axis,&speed,0.0,&raw) && raw==0);
    CHECK(avatar_m_speed_units_to_joint_rad_s(&axis,&speed,0,&measured) && measured==0);
    axis.reduction_ratio=81.0;
    CHECK(avatar_m_joint_rad_s_to_speed_units(&axis,&speed,
          600.0*2.0*PI/(60.0*81.0),&raw) && raw==-600);
    puts("Reducer ratio, reversed direction and zero-offset independence: PASS");

    axis.direction=1;
    const double unit=2.0*PI/(60.0*81.0);
    CHECK(avatar_m_joint_rad_s_to_speed_units(&axis,&speed,.49*unit,&raw) && raw==0);
    CHECK(avatar_m_joint_rad_s_to_speed_units(&axis,&speed,.51*unit,&raw) && raw==1);
    CHECK(avatar_m_joint_rad_s_to_speed_units(&axis,&speed,-.51*unit,&raw) && raw==-1);
    CHECK(avatar_m_joint_rad_s_to_speed_units(&axis,&speed,2999.9*unit,&raw) && raw==3000);
    CHECK(!avatar_m_joint_rad_s_to_speed_units(&axis,&speed,3000.1*unit,&raw) && raw==3000);
    CHECK(!avatar_m_joint_rad_s_to_speed_units(&axis,&speed,-3000.1*unit,&raw) && raw==3000);
    CHECK(!avatar_m_joint_rad_s_to_speed_units(&axis,&speed,NAN,&raw) && raw==3000);
    CHECK(!avatar_m_joint_rad_s_to_speed_units(&axis,&speed,DBL_MAX,&raw) && raw==3000);
    CHECK(!avatar_m_joint_rad_s_to_speed_units(&axis,&speed,0,NULL));
    CHECK(avatar_m_speed_units_to_joint_rad_s(&axis,&speed,30000,&measured));
    double saved=measured;
    CHECK(!avatar_m_speed_units_to_joint_rad_s(&axis,&speed,30001,&measured) && measured==saved);
    CHECK(!avatar_m_speed_units_to_joint_rad_s(&axis,&speed,INT32_MIN,&measured) && measured==saved);
    puts("Quantization, command bounds and feedback plausibility: PASS");

    speed.max_abs_target_units=1200;
    CHECK(!avatar_m_joint_rad_s_to_speed_units(&axis,&speed,1200.1*unit,&raw));
    speed.max_abs_target_units=3001;
    CHECK(!avatar_m_velocity_scale_valid(&axis,&speed));
    speed=(AvatarMVelocityScale){0};
    CHECK(!avatar_m_velocity_scale_valid(&axis,&speed));
    speed=(AvatarMVelocityScale){1,10,3000,30000};
    speed.feedback_units_per_motor_rpm=INFINITY;
    CHECK(!avatar_m_velocity_scale_valid(&axis,&speed));
    speed.feedback_units_per_motor_rpm=10;
    axis.direction=0;
    CHECK(!avatar_m_velocity_scale_valid(&axis,&speed));
    axis.direction=1;
    axis.reduction_ratio=DBL_MAX;
    CHECK(!avatar_m_velocity_scale_valid(&axis,&speed));
    CHECK(!avatar_m_velocity_scale_valid(NULL,&speed));
    puts("Invalid and unconfigured calibration rejection: PASS");

    CHECK(avatar_m_position_scale_default(&axis,51.0));
    CHECK(avatar_m_joint_rad_s_to_speed_units(&axis,&speed,qdot,&raw));
    CanFrame frame;
    CHECK(avatar_m_build_rpdo3(1,0x000F,raw,&frame));
    CHECK(frame.id==0x401 && frame.dlc==7 && frame.data[2]==3 &&
          frame.data[3]==0x58 && frame.data[4]==0x02);
    puts("SI reference to raw RPDO3 fixture: PASS");
    puts("V04.2 VELOCITY UNIT CONVERSION: PASS");
    return EXIT_SUCCESS;
}
