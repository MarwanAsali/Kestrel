import pytest

import jsbsim_env
import plots


@pytest.fixture(scope="session")
def flight(tmp_path_factory):
    """Fly once per test session, and read the log back from its CSV file."""
    path = tmp_path_factory.mktemp("flight") / "flight.csv"
    rows, _ = jsbsim_env.fly()
    jsbsim_env.write_csv(rows, path)
    return plots.load_log(path)
