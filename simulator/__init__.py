"""Local simulator console: a small web server around ``cloversat.sim``.

This package is ground tooling. Nothing in ``cloversat`` imports it, and it is
not part of the installed flight package, so deleting the ``simulator/``
folder removes the server and the web UI without touching satellite code.
"""
