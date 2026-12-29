from _pytest.python import CallSpec


def pytest_configure(config):
    CallSpec.id = property(  # type: ignore[method-assign]
        lambda self: ", ".join(str(v) for v in self.params.values())
    )
