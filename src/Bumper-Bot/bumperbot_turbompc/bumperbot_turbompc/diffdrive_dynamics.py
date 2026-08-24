import jax.numpy as jnp


class DiffDriveDynamics:
    """
    State:
        x = [px, py, theta]

    Control:
        u = [v, omega]
    """

    num_states = 3
    num_controls = 2

    def state_dot(self, x, u, params):
        theta = x[2]
        v = u[0]
        omega = u[1]

        return jnp.array([
            v * jnp.cos(theta),
            v * jnp.sin(theta),
            omega
        ])