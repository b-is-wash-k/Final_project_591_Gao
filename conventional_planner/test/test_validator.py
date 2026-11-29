from conventional_planner.validator import validate_plan


STATE = {
    'robots': [
        {'id': 'robot1', 'status': 'ok', 'colors': ['red']},
        {'id': 'robot2', 'status': 'ok', 'colors': ['blue']},
    ],
    'switches': [
        {'id': 'S1', 'color': 'red', 'mode': 'hold', 'active': False},
    ],
    'doors': [
        {'id': 'D1', 'open': False, 'open_if': {'any_of': ['S1']}},
    ],
    'tasks': [],
    'costs': {
        'robot1': {'HOLD:S1': 2, 'CROSS:D1': 5},
        'robot2': {'HOLD:S1': 3, 'CROSS:D1': 4},
    },
}


def test_valid_hold_and_cross():
    plan = {'robot1': 'HOLD:S1', 'robot2': 'CROSS:D1'}
    assert validate_plan(plan, STATE) == []


def test_rejects_color_mismatch_and_closed_crossing():
    plan = {'robot1': 'CROSS:D1', 'robot2': 'HOLD:S1'}
    errors = validate_plan(plan, STATE)
    assert any('needs a red robot' in error for error in errors)
    assert any('door D1 is closed' in error for error in errors)


def test_rejects_missing_robot_unknown_task_and_duplicate_task():
    errors = validate_plan({'robot1': 'WAIT'}, STATE)
    assert any('robot2 has no task' in error for error in errors)

    errors = validate_plan({'robot1': 'NOT_A_TASK', 'robot2': 'WAIT'}, STATE)
    assert any('unknown task' in error for error in errors)

    errors = validate_plan({'robot1': 'HOLD:S1', 'robot2': 'HOLD:S1'}, STATE)
    assert any('assigned to 2 robots' in error for error in errors)


def test_rejects_unreachable_task():
    state = {
        **STATE,
        'costs': {
            'robot1': {'HOLD:S1': 2},
            'robot2': {},
        },
    }
    errors = validate_plan({'robot1': 'HOLD:S1', 'robot2': 'CROSS:D1'}, state)
    assert any('unreachable' in error for error in errors)


def test_wait_and_synthesized_exit_are_allowed():
    state = {
        **STATE,
        'rooms': [{'id': 'R2', 'exit': True}],
        'costs': {
            'robot1': {'EXIT': 4},
            'robot2': {'EXIT': 3},
        },
    }
    assert validate_plan({'robot1': 'EXIT', 'robot2': 'EXIT'}, state) == []
    assert validate_plan({'robot1': 'WAIT', 'robot2': 'WAIT'}, state) == []


def test_non_mapping_plan_is_rejected():
    assert validate_plan([], STATE) == ['plan must be a mapping of robot ids to task ids']
