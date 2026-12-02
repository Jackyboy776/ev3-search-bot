"""Fake ev3dev2 package - lets the real robot program run on a laptop.

Nothing in search_bot/ knows this package exists: the harness puts
tests/fakes on sys.path ahead of everything else, so "import ev3dev2"
finds these files instead of the brick's library.
"""
