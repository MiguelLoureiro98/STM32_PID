#include "PID.h"
#include <criterion/criterion.h>
#include <criterion/parameterized.h>
#include <criterion/new/assert.h>

#define INIT_DEFAULT_Tt 1.0
#define INIT_PARAM_SIZE 14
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
    cr_assert(eq(dbl, get_Kp(&controller), params->Kp), "Kp not set correctly.\n");
    cr_assert(eq(dbl, get_Ki(&controller), params->Ki), "Ki not set correctly.\n");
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