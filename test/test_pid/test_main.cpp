#include <PIDController.h>
#include <SemanticEnums.h>
#include <unity.h>

void setUp(void) {}
void tearDown(void) {}

void test_upright_pd_output_and_limit(void) {
    PIDController pid;
    pid.update_pid(100.0f, 0.0f, 2.0f);
    pid.output_limit(50.0f);
    const float inputs[2] = {1.0f, 3.0f};
    TEST_ASSERT_EQUAL_INT16(-50, pid.update_pwm_upright(0.0f, inputs));
    const float large_inputs[2] = {-10.0f, 0.0f};
    TEST_ASSERT_EQUAL_INT16(50, pid.update_pwm_upright(0.0f, large_inputs));
}

void test_speed_pi_output_and_limit(void) {
    PIDController pid;
    pid.update_pid(0.5f, 0.1f, 0.0f);
    pid.output_limit(100.0f);
    TEST_ASSERT_EQUAL_INT16(6, pid.update_pwm_speed(10.0f, 0.0f));
    TEST_ASSERT_EQUAL_INT16(7, pid.update_pwm_speed(10.0f, 0.0f));
    TEST_ASSERT_EQUAL_INT16(2, pid.update_pwm_speed(10.0f, 10.0f));
}

void test_turn_pd_output_and_limit(void) {
    PIDController pid;
    pid.update_pid(2.0f, 0.0f, 1.0f);
    pid.output_limit(20.0f);
    TEST_ASSERT_EQUAL_INT16(8, pid.update_pwm_turn(3.0f, 2.0f));
    TEST_ASSERT_EQUAL_INT16(20, pid.update_pwm_turn(100.0f, 0.0f));
}

void test_reset_clears_integral(void) {
    PIDController pid;
    pid.update_pid(0.0f, 1.0f, 0.0f);
    pid.output_limit(1000.0f);
    TEST_ASSERT_EQUAL_INT16(5, pid.update_pwm_speed(5.0f, 0.0f));
    pid.reset();
    TEST_ASSERT_EQUAL_INT16(5, pid.update_pwm_speed(5.0f, 0.0f));
}

int main(int argc, char** argv) {
    (void)argc;
    (void)argv;
    UNITY_BEGIN();
    RUN_TEST(test_upright_pd_output_and_limit);
    RUN_TEST(test_speed_pi_output_and_limit);
    RUN_TEST(test_turn_pd_output_and_limit);
    RUN_TEST(test_reset_clears_integral);
    return UNITY_END();
}
