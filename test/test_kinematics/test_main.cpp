#include <Kinematics.h>
#include <SemanticEnums.h>
#include <unity.h>

void setUp(void) {}
void tearDown(void) {}

void test_forward_straight(void) {
    Kinematics kin;
    kin.set_wheel_distance(100.0f);
    const float motor_speeds[2] = {100.0f, 100.0f};
    float body[2] = {0.0f, 0.0f};
    kin.kinematics_forward(motor_speeds, body);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 100.0f, body[VEL_LINEAR]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, body[VEL_ANGULAR]);
}

void test_forward_spin(void) {
    Kinematics kin;
    kin.set_wheel_distance(100.0f);
    const float motor_speeds[2] = {-50.0f, 50.0f};
    float body[2] = {0.0f, 0.0f};
    kin.kinematics_forward(motor_speeds, body);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, body[VEL_LINEAR]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f, body[VEL_ANGULAR]);
}

void test_forward_zero_wheel_distance_guard(void) {
    Kinematics kin;
    const float motor_speeds[2] = {10.0f, 20.0f};
    float body[2] = {0.0f, 0.0f};
    kin.kinematics_forward(motor_speeds, body);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, body[VEL_ANGULAR]);
}

void test_inverse_roundtrip(void) {
    Kinematics kin;
    kin.set_wheel_distance(200.0f);
    const float body_in[2] = {50.0f, 0.1f};
    float motor_speeds[2] = {0.0f, 0.0f};
    kin.kinematics_inverse(body_in, motor_speeds);
    float body_out[2] = {0.0f, 0.0f};
    kin.kinematics_forward(motor_speeds, body_out);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, body_in[VEL_LINEAR], body_out[VEL_LINEAR]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, body_in[VEL_ANGULAR], body_out[VEL_ANGULAR]);
}

int main(int argc, char** argv) {
    (void)argc;
    (void)argv;
    UNITY_BEGIN();
    RUN_TEST(test_forward_straight);
    RUN_TEST(test_forward_spin);
    RUN_TEST(test_forward_zero_wheel_distance_guard);
    RUN_TEST(test_inverse_roundtrip);
    return UNITY_END();
}
