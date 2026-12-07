.PHONY: stubs
stubs:
	uv run --group dev pybind11-stubgen mujoco -o typings --ignore-all-errors
	uv run --group dev pybind11-stubgen mujoco.viewer -o typings --ignore-all-errors

