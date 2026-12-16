# Inverted Pendulum · Swing-Up and Stabilization in Webots

The pendulum starts hanging down. The controller first moves the cart to build energy. Once the pole is close to upright, it switches to a linear quadratic regulator (LQR).

![Cart-pole world in Webots](assets/world.png)

I developed this exercise with Ioannis Kordonis for the Control Systems Design course at the National Technical University of Athens (NTUA).

## Run the simulation

1. Download the repository and keep the directory structure intact.
2. Install [Webots](https://cyberbotics.com/) and NumPy in the Python environment used by Webots. The world file targets Webots R2025a.
3. Open [InvertedPendulumWorld.wbt](worlds/InvertedPendulumWorld.wbt) in Webots and start the simulation.

The [Python controller](controllers/lqr_controller/lqr_controller.py) runs at the world's 10 ms time step. After five simulated seconds it pauses the world and writes the pole angle in radians to `results/angles.npy`. Copy the existing file before running if you want to keep it.

## What to look for

- **Swing-up.** The controller uses the pendulum's energy error and a PD term that keeps the cart near the centre of the track.
- **Capture.** Below 0.45 rad of absolute angular error, the controller switches to LQR. It returns to swing-up above 1.2 rad. The gap between thresholds reduces repeated switching.
- **Velocity estimates.** The controller filters finite differences of the position and angle measurements. The applied force is limited to ±30 N.

## Lab questions

The accompanying exercise asks students to linearize the dynamics, tune the LQR weights, investigate tracking and replace the velocity filters with a Luenberger observer. A comparison with two PID controllers is optional. The repository provides the starting controller for these experiments.
