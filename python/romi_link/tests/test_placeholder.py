def test_package_imports():
    import romi_link  # noqa: F401


def test_contract_modules_import():
    import romi_link.api  # noqa: F401
    import romi_link.telemetry  # noqa: F401
