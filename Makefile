.PHONY: test sync clean

test:
	python -m pytest tests -q

# Copy core/ into the sketch folders after editing it.
sync:
	python tools/sync_core.py

clean:
	rm -rf build .pytest_cache
