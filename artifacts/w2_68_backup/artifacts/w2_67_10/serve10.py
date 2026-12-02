"""Reuse the loopback and model transport from W2.67-09."""
from runtime10 import HERE, PORT
from model10 import interpret, load_local_profile
import serve09

serve09.HERE = HERE
serve09.PORT = PORT
serve09.interpret = interpret

if __name__ == "__main__":
    load_local_profile()
    raise SystemExit(serve09.main())
