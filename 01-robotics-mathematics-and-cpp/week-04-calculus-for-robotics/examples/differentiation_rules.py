import sympy as sp

# Define symbolic variables
x, t = sp.symbols("x t")

# Example 1: Polynomial differentiation
f = 3*x**4 + 5*x**2 - 7*x + 10
df = sp.diff(f, x)

print("Polynomial:")
print("f(x)  =", f)
print("f'(x) =", df)

# Example 2: Trigonometric differentiation
g = 3*sp.sin(x) + 2*sp.cos(x)
dg = sp.diff(g, x)

print("\nTrigonometric:")
print("g(x)  =", g)
print("g'(x) =", dg)

# Example 3: Chain rule
h = (3*x + 2)**4
dh = sp.diff(h, x)

print("\nChain Rule:")
print("h(x)  =", h)
print("h'(x) =", dh)

# Example 4: Robot joint motion
theta = 2*sp.sin(3*t)

angular_velocity = sp.diff(theta, t)
angular_acceleration = sp.diff(angular_velocity, t)

print("\nRobot Joint Motion:")
print("theta(t) =", theta)
print("omega(t) =", angular_velocity)
print("alpha(t) =", angular_acceleration)

# Evaluate at t = 1 second
print("\nAt t = 1 second:")
print("Angular velocity =", angular_velocity.subs(t, 1).evalf())
print("Angular acceleration =", angular_acceleration.subs(t, 1).evalf())
