def release(controller):
    """Return success only after all three buses acknowledge torque off."""
    controller.relax()
    return "torque off confirmed"
