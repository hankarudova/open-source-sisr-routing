"""Best-known solutions of the original PDPTW instances (used to size the fleet)."""

import json
import logging
from pathlib import Path

logger = logging.getLogger(__name__)

BEST_KNOWN_PATH = Path(__file__).parent / "pdptw_best_known.json"


def load_best_known_solutions(path=BEST_KNOWN_PATH):
    """Return {instance_name: {'vehicles': ..., ...}}; keys starting with '_' are comments."""
    try:
        with open(path, encoding="utf-8") as f:
            data = json.load(f)
    except FileNotFoundError:
        logger.warning(f"Best known solutions file not found: {path}")
        return {}
    except json.JSONDecodeError as e:
        logger.warning(f"Error parsing best known solutions: {e}")
        return {}
    return {k: v for k, v in data.items() if not k.startswith('_')}
