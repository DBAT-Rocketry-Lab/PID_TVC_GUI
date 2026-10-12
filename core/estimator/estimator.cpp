#include "estimator.hpp"
#include <cmath>

namespace tvc {
namespace core {

class ComplementaryFilter : public Estimator {
public:
    explicit ComplementaryFilter(float dt)
        : Estimator(dt),
          filter_gain_(0.98f),  // Default gain favoring gyroscope (high-pass for gyro, low-pass for accel)
          pitch_(0.0f),
          roll_(0.0f),
          yaw_(0.0f),
          initialized_(false) {
        // Constructor implementation
    }

    ~ComplementaryFilter() override = default;

    bool initialize() override {
        // Reset state to known values
        pitch_ = 0.0f;
        roll_ = 0.0f;
        yaw_ = 0.0f;
        initialized_ = true;
        return true;
    }

    bool update(float accel_x, float accel_y, float accel_z,
                float gyro_x, float gyro_y, float gyro_z,
                float& pitch, float& yaw, float& roll) override {
        if (!initialized_) {
            return false;
        }

        // Convert accelerometer data to angles (assuming z is up)
        // Note: This assumes the IMU is oriented with Z-up convention
        float accel_pitch = std::atan2(accel_x, std::sqrt(accel_y*accel_y + accel_z*accel_z));
        float accel_roll  = std::atan2(accel_y, std::sqrt(accel_x*accel_x + accel_z*accel_z));

        // For yaw, we can't get it from accelerometer alone (no gravity reference)
        // So we only update yaw from gyroscope (will drift over time)
        // In a real system, you might use magnetometer for yaw reference

        // Complementary filter:
        // angle = alpha * (angle + gyro * dt) + (1 - alpha) * accel_angle
        // where alpha is the filter gain (typically 0.95-0.98)

        // Calculate time-based updates from gyroscope
        float gyro_pitch = pitch_ + gyro_y * dt_;  // Note: gyro_y corresponds to pitch rate
        float gyro_roll  = roll_  + gyro_x * dt_;  // Note: gyro_x corresponds to roll rate
        float gyro_yaw   = yaw_   + gyro_z * dt_;  // Note: gyro_z corresponds to yaw rate

        // Apply complementary filter
        pitch_ = filter_gain_ * gyro_pitch + (1.0f - filter_gain_) * accel_pitch;
        roll_  = filter_gain_ * gyro_roll  + (1.0f - filter_gain_) * accel_roll;
        yaw_   = gyro_yaw;  // No accelerometer correction for yaw (drifts)

        // Output the estimated angles
        pitch = pitch_;
        roll  = roll_;
        yaw   = yaw_;

        return true;
    }

    void reset() override {
        pitch_ = 0.0f;
        roll_ = 0.0f;
        yaw_ = 0.0f;
        initialized_ = false;
    }

    void setParameters(/* estimator-specific params */) override {
        // For now, we'll just set the filter gain if provided
        // In a more complete implementation, we might accept a struct of parameters
        // This is a placeholder for future enhancement
    }

private:
    float filter_gain_;  // Complementary filter gain (0.0 to 1.0)
    float pitch_;
    float roll_;
    float yaw_;
    bool initialized_;
};

// Factory function to create estimator instances
std::unique_ptr<Estimator> createEstimator(float dt) {
    return std::make_unique<ComplementaryFilter>(dt);
}

} // namespace core
} // namespace tvc
