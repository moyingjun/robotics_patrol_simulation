"""Start the R3 and W2.60 simulation in the existing private runtime."""
from runtime12 import HERE, runtime10
import serve09

serve09.HERE = HERE
serve09.PORT = runtime10.PORT
serve09.interpret = lambda _instruction: {"ok": False, "reason": "model_disabled_in_candidate"}
if __name__ == "__main__":
    raise SystemExit(serve09.main())
