#include "PID.h"
#include <criterion/criterion.h>
#include <criterion/parameterized.h>
#include <criterion/new/assert.h>

#define INIT_DEFAULT_Tt 1.0
#define INIT_PARAM_SIZE 14
#define INIT_ERRORS_SIZE 32
#define EPSILON 0.00001
#undef I // To prevent name clash with controller.I; complex numbers aren't relevant in this context.

TestSuite(getset_tests);

struct init_test_params {

    double Kp;
    double Ki;
    double Kd;
    double tau;
    double umin;
    double umax;
    double Ts;
    double expected_Tt;

};

ParameterizedTestParameters(getset_tests, init_easy){

    static struct init_test_params params[INIT_PARAM_SIZE] = {{0.0, 0.0, 0.0, 0.0, -1.0, 1.0, 1.0, INIT_DEFAULT_Tt}, // all gains are zero (Tt takes its default value of 1.0)
                                                              {3.6, 0.0, 0.0, 0.2, 0.0, 1.0, 0.05, INIT_DEFAULT_Tt}, // Kp !=0, but Ki == 0 (Tt takes its default value of 1.0)
                                                              {0.0, 0.0, 6.7, 0.01, -1.0, 0.0, 50.0, INIT_DEFAULT_Tt}, // Kd != 0, but Ki == 0 (Tt takes its default value of 1.0)
                                                              {2.5, 0.0, 0.5, 1.0, -2.0, 1.0, 0.1, INIT_DEFAULT_Tt}, // Kp and Kd != 0, but Ki == 0 (Tt takes its default value of 1.0)
                                                              {0.0, 2.0, 2.0, 1.5, -1.0, 2.0, 10.0, 1.0}, // Kp == 0, but Ki and Kd != 0; Tt is computed with Kd and Ki, but its value is still 1.0
                                                              {0.0, 1.0, 25.0, 0.7, 0.0, 0.2, 20.0, 5.0}, // Kp == 0, but Ki and Kd != 0; Tt supposed to have a different value
                                                              {5.2, 0.25, 0.0, 0.5, 0.0, 5.0, 0.5, 2.0}, // Kd == 0, but Ki and Kp != 0; Tt should be computed based on Ki only
                                                              {0.3, 0.25, 0.0, 0.5, 0.0, 5.0, 0.5, 2.0}, // same as the previous test, but with a different Kp (the Tt value should be the same)
                                                              {0.0, 1.0 / 9.0, 0.0, 2.0, -3.0, 0.0, 0.01, 3.0}, // Kp and Kd == 0, but Ki != 0; Tt should be computed from Ki alone
                                                              {1.8, 2.0, 18.0, 0.8, -2.6, 6.4, 0.2, 3.0}, // all gains != 0; Tt should be computed from Ki and Kd
                                                              {0.0, 2.0, 3.0, 1.5, -1.0, 2.0, 10.0, 1.2247449}, // Kp == 0, but Ki and Kd != 0; Tt not a rational number
                                                              {5.2, 4.0, 0.0, 0.5, 0.0, 5.0, 0.5, 0.5}, // Kd == 0, but Ki and Kp != 0; Tt < 1
                                                              {0.0, 9.0, 0.0, 2.0, -3.0, 0.0, 0.01, 1.0 / 3.0}, // Kp and Kd == 0, but Ki != 0; Tt < 1
                                                              {1.8, 16.0, 1.0, 0.8, -2.6, 6.4, 0.2, 0.25}}; // all gains != 0; Tt < 1

    size_t nb_params = sizeof(params) / sizeof(struct init_test_params);

    return cr_make_param_array(struct init_test_params, params, nb_params);

}

ParameterizedTest(struct init_test_params *params, getset_tests, init_easy){

    PID controller;
    uint8_t error_codes;

    error_codes = PID_init(&controller, 
                           params->Kp, 
                           params->Ki, 
                           params->Kd, 
                           params->tau, 
                           params->umin, 
                           params->umax, 
                           params->Ts);

    // Test for the correct initialisation of internal values (should always be zero).
    cr_assert(zero(dbl, controller.u), "Initial control action not set to zero.\n");    
    cr_assert(zero(dbl, controller.I), "Integral term is not set to zero.\n");
    cr_assert(zero(dbl, controller.D), "Derivative term is not set to zero.\n");
    cr_assert(zero(dbl, controller.past_y), "Past measurement value is not set to zero.\n");
    cr_assert(zero(dbl, controller.past_e), "Past error value is not set to zero.\n");
    cr_assert(zero(dbl, controller.uv), "Difference between saturated and unsaturated control action is not set to zero.\n");
    cr_assert(zero(dbl, controller.past_uv), "Past difference between saturated and unsaturated control action is not set to zero.\n");

    // Test for the initialised parameters.
    cr_assert(eq(dbl, get_Kp(&controller), params->Kp), "Kp not set correctly.\n"); // TODO: Call controller.Kx directly to decouple
    cr_assert(eq(dbl, get_Ki(&controller), params->Ki), "Ki not set correctly.\n"); //  tests from getters.
    cr_assert(eq(dbl, get_Kd(&controller), params->Kd), "Kd not set correctly.\n");
    cr_assert(eq(dbl, controller.tau, params->tau), "tau not set correctly.\n");
    cr_assert(eq(dbl, controller.Ts, params->Ts), "Ts not set correctly.\n");
    cr_assert(eq(dbl, controller.umin, params->umin), "umin not set correctly.\n");
    cr_assert(eq(dbl, controller.umax, params->umax), "umax not set correctly.\n");

    // Test for Tt.
    cr_assert(epsilon_eq(dbl, controller.Tt, params->expected_Tt, EPSILON), "Tt not computed correctly.\n");

    // Test error codes (no errors should be thrown).
    cr_assert(eq(u8, error_codes, 0b00000000), "Errors thrown when they shouldn't.\n");

}

struct init_test_errors{

    struct init_test_params test_params;
    uint8_t error_code;

};

ParameterizedTestParameters(getset_tests, init_errors){

    // Error tests. Only combinations of 1, 2 and all errors are tested,
    //  as this guarantees that each bit is being set separately and 
    //  each one of them can be set in combination with any of the others.
    static struct init_test_errors errors[INIT_ERRORS_SIZE] = {{{-5.0, 0.0, 0.0, 0.0, -1.0, 1.0, 1.0, INIT_DEFAULT_Tt}, 0b00000001}, // Kp < 0
                                                               {{0.0, -1.0 / 9.0, 0.0, 2.0, -3.0, 0.0, 0.01, 3.0}, 0b00000010}, // Ki < 0; Tt computed from Ki
                                                               {{0.0, -1.0, 25.0, 0.7, 0.0, 0.2, 20.0, 5.0}, 0b00000010}, // Ki < 0; Tt computed from Ki and Kd
                                                               {{1.8, 2.0, -18.0, 0.8, -2.6, 6.4, 0.2, 3.0}, 0b00000100}, // Kd < 0; Tt computed from Ki and Kd
                                                               {{1.8, 2.0, 18.0, 0.8, 2.0, 1.0, 0.2, 3.0}, 0b00001000}, // umin > umax; umin > 0, umax > 0
                                                               {{1.8, 2.0, 18.0, 0.8, 5.0, 0.0, 0.2, 3.0}, 0b00001000}, // umin > umax; umin > 0, umax == 0
                                                               {{1.8, 2.0, 18.0, 0.8, 3.2, -1.6, 0.2, 3.0}, 0b00001000}, // umin > umax; umin > 0, umax < 0
                                                               {{1.8, 2.0, 18.0, 0.8, 0.0, -1.6, 0.2, 3.0}, 0b00001000}, // umin > umax; umin == 0, umax < 0
                                                               {{1.8, 2.0, 18.0, 0.8, -0.9, -1.6, 0.2, 3.0}, 0b00001000}, // umin > umax; umin < 0, umax < 0
                                                               {{1.8, 2.0, 18.0, 0.8, -1.0, -1.0, 0.2, 3.0}, 0b00001000}, // umin == umax; negative values
                                                               {{1.8, 2.0, 18.0, 0.8, 3.0, 3.0, 0.2, 3.0}, 0b00001000}, // umin == umax; positive values
                                                               {{1.8, 2.0, 18.0, 0.8, 0.0, 0.0, 0.2, 3.0}, 0b00001000}, // umin == umax; zero values
                                                               {{1.8, 16.0, 1.0, 0.8, -2.6, 6.4, -0.2, 0.25}, 0b00010000}, // Ts < 0
                                                               {{1.8, 16.0, 1.0, 0.8, -2.6, 6.4, 0.0, 0.25}, 0b00010000}, // Ts == 0
                                                               {{0.3, 0.25, 0.0, -0.5, 0.0, 5.0, 0.5, 2.0}, 0b00100000}, // tau < 0
                                                               {{-2.0, -1.0 / 9.0, 0.0, 2.0, -3.0, 0.0, 0.01, 3.0}, 0b00000011}, // Kp and Ki < 0; Tt computed from Ki
                                                               {{-0.8, -1.0, 25.0, 0.7, 0.0, 0.2, 20.0, 5.0}, 0b00000011}, // Kp and Ki < 0; Tt computed from Ki and Kd
                                                               {{-5.0, 0.0, -30.0, 0.0, -1.0, 1.0, 1.0, INIT_DEFAULT_Tt}, 0b00000101}, // Kp and Kd < 0
                                                               {{-5.0, 0.0, 0.0, 0.0, 2.0, 1.0, 1.0, INIT_DEFAULT_Tt}, 0b00001001}, // Kp < 0 and umin > umax
                                                               {{-5.0, 0.0, 0.0, 0.0, 0.0, 1.0, -2.5, INIT_DEFAULT_Tt}, 0b00010001}, // Kp and Ts < 0
                                                               {{-5.0, 0.0, 0.0, -0.5, -1.0, 1.0, 1.0, INIT_DEFAULT_Tt}, 0b00100001}, // Kp and tau < 0
                                                               {{0.8, -1.0, -25.0, 0.7, 0.0, 0.2, 20.0, 5.0}, 0b00000110}, // Ki and Kd < 0; Tt computed from Ki and Kd
                                                               {{0.8, -1.0, 25.0, 0.7, 5.0, 0.2, 20.0, 5.0}, 0b00001010}, // Ki < 0 and umin > umax
                                                               {{0.8, -1.0, 25.0, 0.7, 0.0, 0.2, -0.9, 5.0}, 0b00010010}, // Ki and Ts < 0
                                                               {{0.8, -1.0, 25.0, -0.7, 0.0, 0.2, 20.0, 5.0}, 0b00100010}, // Ki and tau < 0
                                                               {{1.8, 2.0, -18.0, 0.8, 0.0, -7.1, 0.2, 3.0}, 0b00001100}, // Kd < 0 and umin > umax
                                                               {{1.8, 2.0, -18.0, 0.8, -2.6, 6.4, -10.7, 3.0}, 0b00010100}, // Kd and Ts < 0
                                                               {{1.8, 2.0, -18.0, -2.4, -2.6, 6.4, 0.2, 3.0}, 0b00100100}, // Kd and tau < 0
                                                               {{1.8, 2.0, 18.0, 0.8, 2.5, -1.9, -1.1, 3.0}, 0b00011000}, // umin > umax and Ts < 0
                                                               {{1.8, 2.0, 18.0, -1.2, 4.3, 0.0, 0.2, 3.0}, 0b00101000}, // umin > umax and tau < 0
                                                               {{1.8, 16.0, 1.0, -0.1, -2.6, 6.4, -0.001, 0.25}, 0b00110000}, // Ts < 0 and tau < 0
                                                               {{-1.8, -16.0, -1.0, -0.8, 2.6, -6.4, -0.2, 0.25}, 0b00111111}}; // All errors active at once

    size_t nb_params = sizeof(errors) / sizeof(struct init_test_errors);

    return cr_make_param_array(struct init_test_errors, errors, nb_params);

}

ParameterizedTest(struct init_test_errors *params, getset_tests, init_errors){

    PID controller;
    uint8_t error_codes;

    error_codes = PID_init(&controller,
                           params->test_params.Kp,
                           params->test_params.Ki,
                           params->test_params.Kd,
                           params->test_params.tau,
                           params->test_params.umin,
                           params->test_params.umax,
                           params->test_params.Ts);

    // Test error codes.
    cr_assert(eq(u8, error_codes, params->error_code, "Wrong errors raised.\n"));

    // Tests for correct parameter initialisation (this should be independent of error codes).
    cr_assert(zero(dbl, controller.u), "Initial control action not set to zero.\n");    
    cr_assert(zero(dbl, controller.I), "Integral term is not set to zero.\n");
    cr_assert(zero(dbl, controller.D), "Derivative term is not set to zero.\n");
    cr_assert(zero(dbl, controller.past_y), "Past measurement value is not set to zero.\n");
    cr_assert(zero(dbl, controller.past_e), "Past error value is not set to zero.\n");
    cr_assert(zero(dbl, controller.uv), "Difference between saturated and unsaturated control action is not set to zero.\n");
    cr_assert(zero(dbl, controller.past_uv), "Past difference between saturated and unsaturated control action is not set to zero.\n");

    cr_assert(eq(dbl, controller.Kp, params->test_params.Kp), "Kp not set correctly.\n");
    cr_assert(eq(dbl, controller.Ki, params->test_params.Ki), "Ki not set correctly.\n"); 
    cr_assert(eq(dbl, controller.Kd, params->test_params.Kd), "Kd not set correctly.\n");
    cr_assert(eq(dbl, controller.tau, params->test_params.tau), "tau not set correctly.\n");
    cr_assert(eq(dbl, controller.Ts, params->test_params.Ts), "Ts not set correctly.\n");
    cr_assert(eq(dbl, controller.umin, params->test_params.umin), "umin not set correctly.\n");
    cr_assert(eq(dbl, controller.umax, params->test_params.umax), "umax not set correctly.\n");

    // Tests whether Tt is calculated correctly when there's an error.
    cr_assert(epsilon_eq(dbl, controller.Tt, params->test_params.expected_Tt, EPSILON), "Tt not computed correctly.\n");

}