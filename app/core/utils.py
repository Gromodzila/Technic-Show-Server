"""Small general-purpose utilities."""


def b_partial(func, *args, **kwargs):
    """Returns a wrapper that ignores extra Qt signal arguments when invoking `func`."""
    return lambda *a: func(*args, **kwargs)
