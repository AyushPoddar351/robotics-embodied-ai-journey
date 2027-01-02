import sympy as sp
import numpy as np

# Define symbolic variables
x, y = sp.symbols("x y")

# Define a multivariable function
f = x**2 + 3*x*y + 2*y**2

# First-order partial derivatives
df_dx = sp.diff(f, x)
df_dy = sp.diff(f, y)

# Second-order partial derivatives
df_dxx = sp.diff(df_dx, x)
df_dyy = sp.diff(df_dy, y)

# Mixed partial derivatives
df_dxy = sp.diff(df_dx, y)
df_dyx = sp.diff(df_dy, x)

print("Function:", f)

print("\nFirst-order derivatives:")
print("df/dx =", df_dx)
print("df/dy =", df_dy)

print("\nSecond-order derivatives:")
print("d2f/dx2 =", df_dxx)
print("d2f/dy2 =", df_dyy)
print("d2f/dxdy =", df_dxy)
print("d2f/dydx =", df_dyx)

# Evaluate at x=2, y=1
point = {x: 2, y: 1}

gradient = np.array([
    float(df_dx.subs(point)),
    float(df_dy.subs(point))
])

print("\nGradient at (2,1):", gradient)

# Verify equality of mixed partial derivatives
assert sp.simplify(df_dxy - df_dyx) == 0

print("Mixed partial derivatives match.")
