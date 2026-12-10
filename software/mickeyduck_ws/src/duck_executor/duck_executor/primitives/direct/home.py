from ...policy_runtime import HOME, JOINTS


def targets(_):
    return dict(zip(JOINTS, HOME, strict=True))
