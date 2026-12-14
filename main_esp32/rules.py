# rules.py: This file contains all the rules of noughts and crosses and the machine's moves.

# Only functions are present in this code, no hardware.
# A board is a list of 9 boxes, index 0-8 row by row (box 1-9 on the paper).
# Row 0 is nearest the arm. The player always goes first.
#
# Levels:
#   Easy mode -> the robot takes its wins but only blocks you half the time
#   Hard mode -> the robot takes its wins and always blocks
#   Impossible -> the robot plays perfectly (centre or a corner first, then minimax)

# After each game, if a player wins the level is one harder, and machine win means one level easier.
#
# Version history:
#   7 Dec 2026   first version; board_text() prints the board after each mark
#
# Claude AI was used to code the different modes of difficulty and Minimax algorithm and also to check that all the other game logic is correct, using Opus 5.5. The logic was fed into the LLM.
# The prompting strategy was to feed the LLM what we wanted for each of the levels, then check its moves by playing it.
import random

# What a box can hold, and the levels (easiest first)
EMPTY, PLAYER, MACHINE = 0, 1, 2
EASY, HARD, IMPOSSIBLE = 0, 1, 2
LEVEL_NAMES = ("Easy", "Hard", "Impossible")

# The eight ways to get three in a line
LINES = ((0, 1, 2), (3, 4, 5), (6, 7, 8),      # rows
         (0, 3, 6), (1, 4, 7), (2, 5, 8),      # columns
         (0, 4, 8), (2, 4, 6))                 # diagonals
# Impossible's first move: the centre, else a corner
CENTRE = 4
CORNERS = (0, 2, 6, 8)


def new_board():
    """A fresh board for a new game.
    Out: a list of nine EMPTYs."""
    return [EMPTY] * 9


def free_boxes(board):
    """The boxes still empty.
    In: a board. Out: their indexes (0-8), in order."""
    return [i for i in range(9) if board[i] == EMPTY]


def winner(board):
    """Who has three in a line.
    In: a board. Out: PLAYER or MACHINE, else None."""
    for a, b, c in LINES:
        if board[a] != EMPTY and board[a] == board[b] == board[c]:
            return board[a]
    return None


def is_full(board):
    """Is the board full?
    In: a board. Out: True when no box is empty."""
    return EMPTY not in board


def finishing_boxes(board, who):
    """Boxes where `who` would complete a line: where they'd win, so the
    other side must block there.
    In: a board and PLAYER or MACHINE. Out: a list of empty boxes (0-8)."""
    found = []
    for line in LINES:                           # two of theirs and one gap
        marks = [board[i] for i in line]
        if marks.count(who) == 2 and marks.count(EMPTY) == 1:
            box = line[marks.index(EMPTY)]
            if box not in found:
                found.append(box)
    return found


def _pick(choices, rng):
    """One choice at random.
    In: a non-empty list and a random source with getrandbits() (in every
    MicroPython). Out: one of its items."""
    return choices[rng.getrandbits(16) % len(choices)]


# Minimax: _score() tries every move and calls itself after each one, so it
# looks ahead to the end of the game. By Impossible's second move only 6 boxes
# are free (at most 720 move orders), quick enough on an ESP32.
def _score(board, to_move, depth):
    """How good the board is for the machine if both sides play their best.
    In: a board (put back as it was), whose turn it is, moves imagined so far.
    Out: 10 - depth for a machine win, depth - 10 for a player win, 0 for a
    draw. Taking off depth makes a quicker win score higher and a slower
    loss score less badly."""
    w = winner(board)
    if w == MACHINE:
        return 10 - depth
    if w == PLAYER:
        return depth - 10
    free = free_boxes(board)
    if not free:
        return 0
    best = None
    other = PLAYER if to_move == MACHINE else MACHINE
    for i in free:                               # try each move, look ahead, undo it
        board[i] = to_move
        s = _score(board, other, depth + 1)
        board[i] = EMPTY
        # the machine takes the highest score, the player the lowest
        if best is None or (s > best if to_move == MACHINE else s < best):
            best = s
    return best

def best_boxes(board):
    """Every box a perfect machine could play now. They are all equally good,
    so one is picked at random and Impossible doesn't repeat its games.
    In: a board with the machine to move (put back as it was). Out: a list of boxes."""
    scores = []
    for i in free_boxes(board):
        board[i] = MACHINE
        scores.append((_score(board, PLAYER, 1), i))
        board[i] = EMPTY
    top = max(s for s, _ in scores)
    return [i for s, i in scores if s == top]

def machine_move(board, level, rng=random):
    """Box the machine plays on this board at this level. The steps below go in
    order: win, block, then a random box (Easy, Hard) or minimax (Impossible).
    In: the board (not changed), the level (EASY, HARD or IMPOSSIBLE) and a
    random source with getrandbits().
    Out: the box index, 0-8. Raises ValueError if the board is full."""
    free = free_boxes(board)
    if not free:
        raise ValueError("the board is full")
    wins = finishing_boxes(board, MACHINE)       # 1. every level wins if it can
    if wins:
        return _pick(wins, rng)
    blocks = finishing_boxes(board, PLAYER)      # 2. block: Easy only on a coin toss
    if blocks and (level >= HARD or rng.getrandbits(1)):
        return _pick(blocks, rng)
    if level < IMPOSSIBLE:                       # 3. Easy and Hard: any free box
        return _pick(free, rng)
    if MACHINE not in board:                     # 4. Impossible's first move is fixed
        if board[CENTRE] == EMPTY:
            return CENTRE
        return _pick([c for c in CORNERS if board[c] == EMPTY], rng)
    return _pick(best_boxes(board), rng)         # 5. Impossible after that: minimax


def board_text(board):
    """The board for the serial monitor: row furthest from the arm on top
    (where the dash and dot scripts start), rack's start end on the left.
    - is the player's dash, o the machine's dot, . empty.
    In: a board. Out: three lines of text."""
    return "\n".join("  " + " ".join(".-o"[board[row * 3 + col]] for col in range(3))
                     for row in (2, 1, 0))


def next_level(level, result):
    """The next game's level, never past EASY or IMPOSSIBLE.
    In: this game's level and result (PLAYER won, MACHINE won, or None for a draw).
    Out: one level harder after a player win, one easier after a machine win,
    the same after a draw."""
    if result == PLAYER:
        return min(level + 1, IMPOSSIBLE)
    if result == MACHINE:
        return max(level - 1, EASY)
    return level
