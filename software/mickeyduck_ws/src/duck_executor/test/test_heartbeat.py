from duck_executor.heartbeat import ConsoleHeartbeat, LEASE

OWNER, OTHER = "a"*32, "b"*32


def test_only_fresh_owner_can_keep_goal_alive():
    h = ConsoleHeartbeat()
    first = h.challenge(0.)
    assert not h.bind(OWNER, first, 0.)
    h.reply(OWNER, first, 0.02)
    assert h.bind(OWNER, first, 0.03)
    second = h.challenge(0.08)
    h.reply(OTHER, second, 0.09)
    h.reply(OWNER, first, 0.11)  # Duplicate cannot extend issuance.
    assert not h.check(LEASE)
    h.reply(OWNER, second, LEASE + 0.001)
    assert not h.check(LEASE + 0.002)


def test_reordering_delay_reconnect_and_new_goal():
    h = ConsoleHeartbeat()
    first = h.challenge(0.)
    second = h.challenge(0.04)
    h.reply(OWNER, second, 0.06)
    h.reply(OWNER, first, 0.07)
    assert h.bind(OWNER, second, 0.1)
    assert h.check(0.15)
    h.reply(OWNER, second, 0.17)
    assert not h.check(0.20)
    third = h.challenge(0.21)
    h.reply(OTHER, third, 0.22)
    assert not h.bind(OTHER, third, 0.22)
    h.release()
    assert not h.bind(OWNER, first, 0.22)
    assert h.bind(OTHER, third, 0.22)


def test_goal_discovery_delay_requires_an_unbroken_lease():
    h = ConsoleHeartbeat()
    goal_token = h.challenge(0.)
    h.reply(OWNER, goal_token, 0.01)
    for now in [0.05, 0.10, 0.15, 0.20, 0.25]:
        h.reply(OWNER, h.challenge(now), now + 0.01)
    assert h.fresh(OWNER, goal_token, 0.27)
    # After a missed lease, the same socket can submit only a new goal token.
    new = h.challenge(0.50)
    h.reply(OWNER, new, 0.51)
    assert not h.fresh(OWNER, goal_token, 0.52)
    assert h.fresh(OWNER, new, 0.52)
