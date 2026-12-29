"""Operating-system and embedded board adapters; device protocols stay in the SDK."""
from .board import current_board, detect_board, registered_boards

__all__ = ['current_board', 'detect_board', 'registered_boards']
