def step(speed, duration, elapsed):
    return (0., "duration reached") if elapsed >= duration else (speed, "")
