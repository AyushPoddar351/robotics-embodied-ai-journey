import numpy as np


def forward_difference(f, x, h):
    return (f(x + h) - f(x)) / h


def backward_difference(f, x, h):
    return (f(x) - f(x - h)) / h


def central_difference(f, x, h):
    return (f(x + h) - f(x - h)) / (2 * h)


def main():
    f = lambda x: x**2
    exact = 4.0

    x = 2.0
    h = 0.1

    forward = forward_difference(f, x, h)
    backward = backward_difference(f, x, h)
    central = central_difference(f, x, h)

    print("Exact derivative:", exact)
    print("Forward:", forward)
    print("Backward:", backward)
    print("Central:", central)

    print("\nAbsolute errors:")
    print("Forward:", abs(forward - exact))
    print("Backward:", abs(backward - exact))
    print("Central:", abs(central - exact))


if __name__ == "__main__":
    main()
