def f(x):
    return x**2


def numerical_derivative(func, x, h=0.0001):
    return (func(x + h) - func(x)) / h


x = 3

approximation = numerical_derivative(f, x)
analytical = 2 * x

print("Numerical derivative:", approximation)
print("Analytical derivative:", analytical)
