#ifndef KINEMATICS_API_PRIVATE_H
#define KINEMATICS_API_PRIVATE_H

static inline float sqr(float x) {
    return x * x;
}

kinematics_error_code_t Kinematics_Inverse(const kinematics_robot_object_t *self, const kinematics_point_t *p_point_target, kinematics_theta_t *p_theta_target);
kinematics_error_code_t Kinematics_Forward(const kinematics_robot_object_t *self, const kinematics_theta_t *p_theta_target, kinematics_point_t *p_point_target);

#endif // KINEMATICS_API_PRIVATE_H