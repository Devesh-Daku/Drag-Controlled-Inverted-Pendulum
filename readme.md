# Reaction Wheel Inverted Pendulum

A self-balancing pendulum built on a wooden frame with 3D printed parts. It uses a low-RPM DC motor as a reaction wheel and an MPU6050 sensor for feedback, all controlled by an Arduino Uno.

![Demo of the working pendulum](./media/balancing_demo.gifmedia/balancing_demo.gif)

---

## 🛠️ Hardware & Mechanical Design

The system was built using readily available components and custom 3D printed parts.

| Component | Model/Spec | Purpose |
| :--- | :--- | :--- |
| Microcontroller | Arduino Uno | Runs the control loop and sensor fusion |
| Sensor | MPU6050 IMU | Measures tilt angle |
| Actuator | Low RPM DC Motor | The reaction wheel |
| Motor Driver | L298N | Controls the motor's speed and direction |
| Power Supply | 12V DC Battery | Powers the motor and Arduino |

The mechanical structure is a wooden rod pivoted in the middle. The DC motor and the 3D printed "puddle" (flywheel) are mounted on one end. Due to their significant weight, a smaller **counterweight** was added to the opposite end. This reduces the torque required from the motor to balance the system, making it more efficient.

!(media/3d_printed_parts.jpg)

---

## 💡 How It Works

The project balances using a closed-loop PID control system combined with sensor fusion.

### 1. Sensor Fusion: The Complementary Filter
To get a stable angle, data from the MPU6050's accelerometer and gyroscope are fused.
* **Gyroscope:** Very responsive to quick changes, but it "drifts" over time.
* **Accelerometer:** Stable over the long term (it knows which way is down), but noisy and slow to respond to quick movements.

The **Complementary Filter** combines the best of both worlds. A simple implementation looks like this:
`angle = 0.98 * (angle + gyro_rate * dt) + 0.02 * accel_angle`

My analysis showed the raw sensor data was noisy. The filter provided a much cleaner signal for the controller.

![Graph of raw vs. filtered MPU6050 data](media/mpu_noise_analysis.png)
*(Here, you would use your screenshot showing the noisy signal)*

### 2. PID Control
The filtered angle is fed into a PID controller. The controller's job is to calculate how fast the motor needs to spin—and in which direction—to create a reaction torque that pushes the pendulum back to its vertical setpoint (0 degrees).

---

## 📈 Results & Performance

The system was successfully tuned to self-balance. The analysis below shows the MPU6050's step response when the rod was moved by hand, demonstrating the sensor's latency and responsiveness before the control loop was implemented.

![Graph showing MPU6050 step response](media/step_response_test.png)
*(Here, you would use your screenshot from the "jest" movement test)*

The final working prototype is stable, effectively correcting for small disturbances and maintaining a vertical position.

![A photo of the final working prototype](media/final_prototype.jpg)

---

## How to Replicate

1.  **Clone the repository:**
    ```sh
    git clone [https://github.com/your-username/inverted-pendulum-project.git](https://github.com/your-username/inverted-pendulum-project.git)
    ```
2.  **3D Print:** Print the required parts for the flywheel/puddle.
3.  **Assemble:** Build the wooden structure and mount the components.
4.  **Upload Code:** Flash the code from `/src/pendulum_controller.ino` to the Arduino Uno.
5.  **Power On:** Carefully hold the pendulum upright and then connect the 12V power supply.