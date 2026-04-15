class PIDController {
private:
    float kp, ki, kd;
    float integral, prev_error;

public:
    PIDController(float p, float i, float d) : kp(p), ki(i), kd(d), integral(0.0f), prev_error(0.0f) {}

    float compute(float setpoint, float measured_value, float dt) {
        float error = setpoint - measured_value;
        integral += error * dt;
        float derivative = (error - prev_error) / dt;
        prev_error = error;
        
        // Trả về tín hiệu điều khiển (PWM hoặc Torque cho motor bánh đà)
        return (kp * error) + (ki * integral) + (kd * derivative);
    }
    
    void reset() {
        integral = 0.0f;
        prev_error = 0.0f;
    }
};
