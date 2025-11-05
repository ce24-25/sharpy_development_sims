# Auto-generated controller gains from Python optimization
import numpy as np

# Optimized controller gains
gains_p = [0.1, 0.0, 0.0]  # P, I, D
gains_pi = [0.1, 0.01, 0.0]  # P, I, D
gains_pid = [0.1, 0.01, 0.001]  # P, I, D

# Usage in your SHARPy simulation:
# gains = gains_p    # for P control
# gains = gains_pi   # for PI control
# gains = gains_pid  # for PID control

# Original gains from your code:
# gains_original = [0.3, 0.1, 0.0]
