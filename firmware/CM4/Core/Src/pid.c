#include "pid.h"
#include "drive_control_config.h"
#include <math.h>
#include <stddef.h>

const PID_WheelConfig_t pid_left_config = { .kp = DRIVE_LEFT_KP, .ki =
DRIVE_LEFT_KI_PER_S, .integral_limit_pwm = DRIVE_PI_INTEGRAL_LIMIT_PWM,
		.zero_setpoint_rpm = DRIVE_ZERO_SETPOINT_RPM, .stopped_rpm =
		DRIVE_STOPPED_RPM };

const PID_WheelConfig_t pid_right_config = { .kp = DRIVE_RIGHT_KP, .ki =
DRIVE_RIGHT_KI_PER_S, .integral_limit_pwm = DRIVE_PI_INTEGRAL_LIMIT_PWM,
		.zero_setpoint_rpm = DRIVE_ZERO_SETPOINT_RPM, .stopped_rpm =
		DRIVE_STOPPED_RPM };

static PID_WheelState_t left_state;
static PID_WheelState_t right_state;

static float clampf(float value, float low, float high) {
	return fminf(high, fmaxf(low, value));
}

void PID_WheelReset(PID_WheelState_t *state) {
	if (state != NULL) {
		state->integral_pwm = 0.0f;
		state->command_direction = 0;
	}
}

float PID_WheelStep(PID_WheelState_t *state, const PID_WheelConfig_t *config,
		float setpoint_rpm, float measured_rpm, float dt_s) {
	if (state == NULL || config == NULL) {
		return 0.0f;
	}

	// zatrzymanie kola przy niskich predkosciach i hamowanie
	if (fabsf(setpoint_rpm) <= config->zero_setpoint_rpm) {
		PID_WheelReset(state);
		if (fabsf(measured_rpm) <= config->stopped_rpm) {
			return 0.0f;
		}
		float braking = -config->kp * measured_rpm;
		return clampf(braking, -100.0f, 100.0f);
	}

	// kierunek obrotów
	const int direction = setpoint_rpm > 0.0f ? 1 : -1;

	// zmiana kierunku?
	if (direction != state->command_direction) {
		//tak -> zerujemy calke
		state->integral_pwm = 0.0f;
		state->command_direction = direction;
	}

	const float error = setpoint_rpm - measured_rpm;

	const float base = config->kp * error;

	const float delta_i = config->ki * error * dt_s;
	const float candidate_i = clampf(state->integral_pwm + delta_i,
			-config->integral_limit_pwm, config->integral_limit_pwm);

	const float candidate_output = base + candidate_i;

	// Anti-windup
	if (!((candidate_output > 100.0f && delta_i > 0.0f)
			|| (candidate_output < -100.0f && delta_i < 0.0f))) {
		//jesli nowa wartosc calki nie powoduje wyjscie sygnalu pwm poza 100% aktualizujemy wartosc calki
		state->integral_pwm = candidate_i;
	}

	// Wyjście regulatora
	float output = base + state->integral_pwm;

	// Ograniczenie PWM
	return clampf(output, -100.0f, 100.0f);
}

void PID_Init(void) {
	PID_Reset();
}

void PID_Reset(void) {
	PID_WheelReset(&left_state);
	PID_WheelReset(&right_state);
}

float getOutputLeft(float setpoint_rpm, float measured_rpm, float dt_s) {
	return PID_WheelStep(&left_state, &pid_left_config, setpoint_rpm,
			measured_rpm, dt_s);
}

float getOutputRight(float setpoint_rpm, float measured_rpm, float dt_s) {
	return PID_WheelStep(&right_state, &pid_right_config, setpoint_rpm,
			measured_rpm, dt_s);
}
