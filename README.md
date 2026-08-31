# IMU visualizer

Live view of the QMI8658 on the Waveshare ESP32-S3 / RP2350 Touch-LCD-3.49 boards:
scrolling accel + gyro plots, and a 3D board that tilts with the real one.

## Install (once)

    pip install pyserial pyqtgraph PyQt5 PyOpenGL numpy

## Run

    python imu_viz.py --list            # show serial ports
    python imu_viz.py --port COM6

Close any serial monitor first -- a COM port can only be opened by one program
at a time. (`west espressif monitor` will hold it.)

## Wire format

The firmware prints one line per sample; every value is an integer in
milli-units so the firmware needs no floating-point printf:

    I,<n>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>,<temp>

    ax/ay/az   milli-m/s^2    (9784 = 9.784 m/s^2)
    gx/gy/gz   milli-rad/s
    temp       milli-degC

Every other line (banner, Zephyr logs, boot ROM chatter) starts with something
else and is echoed to the terminal as `[dev] ...`.

## Options

    --alpha 0.98    complementary filter weight; higher trusts the gyro more
                    (smoother, drifts more), lower trusts gravity more
                    (steadier, jitters when the board is accelerated)
    --history 500   samples kept on screen
    --port COM6     required when more than one serial port is present

## Notes

- **Yaw drifts.** Roll and pitch are corrected against gravity, so they are
  absolute. Gravity says nothing about heading, so yaw is pure gyro
  integration and will wander. Fixing that needs a magnetometer; this board
  does not have one. The "Zero yaw" button re-centres it.
- The orange face is +X (forward) and the blue face is the "display" side, so
  the box is never ambiguous about which way up it is.
- Serial reading runs on its own thread and hands samples to the GUI through a
  queue -- the same producer/consumer split we would use on-device with a
  `k_msgq`. A stalled port cannot freeze the window.
