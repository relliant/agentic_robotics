"""Lazy kinematics service composition helpers."""


def create_client(config_path=None, device="cuda"):
    from .service import create_client as factory
    return factory(config_path, device=device)


__all__ = ["create_client"]
