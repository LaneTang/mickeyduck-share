import pytest
from agent_channel_runtime.ledger import Ledger


def test_retry_history_and_reopen(tmp_path):
    path = tmp_path / "channel.sqlite3"
    log = Ledger(path)
    row, created = log.append("test-1", "Codex", "Rebuilt ROS", "Passed")
    assert row["sequence"] == 1 and created
    assert log.append("test-1", "Codex", "Rebuilt ROS", "Passed")[1] is False
    with pytest.raises(ValueError, match="different entry"):
        log.append("test-1", "Codex", "Rebuilt ROS", "Failed")
    log.append("test-1", "Claude", "Checked camera", "Tag seen")
    log.db.close()
    log = Ledger(path)
    assert [r["agent"] for r in log.history(0, 1)] == ["Codex"]
    assert [r["agent"] for r in log.history(1, 100)] == ["Claude"]
    assert not log.history(2**64 - 1, 1)
    with pytest.raises(ValueError, match="nonblank"):
        log.append("empty", "Codex", " ", "done")
    log.db.close()
