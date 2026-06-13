# Iterative Inverse Kinematic Engine (IIK Engine)

A high-performance Python/C library for computing the inverse kinematics of a multi-link robotic arm. It uses an iterative, gradient-descent-based numerical approach to solve the joint angles required to reach specific spatial coordinates.

The core math is written in C and compiled as a shared library (`clibrary.so`), allowing you to leverage Python's ease-of-use without sacrificing computational speed.

## Structure

- **`iik_engine/`**: The core, installable Python library. It has zero external dependencies (pure Python & C).
- **`examples/`**: A collection of example scripts demonstrating how to use the engine for 2D visual simulation, hardware control, and performance benchmarking.

## Installation

You can install the core engine using `pip` or `uv`:

```bash
# Install the core engine locally
uv pip install -e .
```

If you wish to run the examples, you will need to install the extra dependencies (like `pygame`, `pyserial`, etc.):

```bash
# Install the dependencies required for the examples
uv pip install -r examples/requirements.txt
```

## Running the Examples

After installing both the engine and the example requirements, you can run any of the example scripts.

For example, to run the 2D visual simulation (where the robotic arm follows your mouse):
```bash
python examples/pygame_2d_simulation.py
```

To run a speed benchmark comparing the pure-Python vs. C-library execution times:
```bash
python examples/benchmark_speed.py
```

## Mathematical Foundation

The IIK engine avoids complex matrix inversions (like the Jacobian pseudo-inverse) and instead treats inverse kinematics as an error-minimization problem using **Gradient Descent**.

The arm is modeled using **absolute angles** relative to the global X-axis. For an arm with $N$ links of lengths $l_i$ and angles $\theta_i$, the end-effector position $(x, y)$ is:

$$
x = \sum_{i=1}^{N} l_i \cos(\theta_i)
$$

$$
y = \sum_{i=1}^{N} l_i \sin(\theta_i)
$$

To reach a target $(x_{target}, y_{target})$, the Mean Squared Error (MSE) loss is minimized:

$$
L = (x - x_{target})^2 + (y - y_{target})^2
$$

By calculating the partial derivative of the loss $L$ with respect to each joint angle $\theta_j$, we get the gradient:

$$
\frac{\partial L}{\partial \theta_j} = 2 l_j \Big[ (y - y_{target})\cos(\theta_j) - (x - x_{target})\sin(\theta_j) \Big]
$$

The engine iteratively updates each angle against this gradient by a defined learning rate to smoothly converge the end-effector to the target.
