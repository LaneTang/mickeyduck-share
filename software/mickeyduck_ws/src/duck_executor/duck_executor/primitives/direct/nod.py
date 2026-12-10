import math


def amplitude(start, lower, upper):
    positive, negative = upper-start, start-lower
    return min(0.20, positive) if positive >= negative else -min(0.20, negative)


def offset(amplitude, elapsed):
    return amplitude * (1 - math.cos(elapsed * math.tau / 0.8)) / 2
