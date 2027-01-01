"""A capacitor's chip comes from the schematic, never from where the capacitor stands."""
import pytest

from pcb_fast_route import cap_owner
from pcb_fast_route.si_pi import Check
from test_si_pi import Draw

NETS = {'V5': [('U_5V', '6'), ('L_5V', '1'), ('C_5V_OUT', '1'), ('U_PA', '6'), ('C_PA_10U', '1'), ('U_A3V3', '1'),
               ('U_A3V3_ADC', '1'), ('C_A3V3_IN', '1'), ('C_A3V3_IN_ADC', '1'), ('C_9', '1'), ('C_RET', '1')],
        'BYP': [('U_PA', '2'), ('C_7', '1')],
        'MIC': [('J_1', '1'), ('C_8', '1')], 'AIN': [('U_PA', '3'), ('C_8', '2')],
        'GND': [(c, '2') for c in ('C_5V_OUT', 'C_PA_10U', 'C_A3V3_IN', 'C_A3V3_IN_ADC', 'C_9', 'C_7', 'C_RET')]
        + [('U_5V', '2'), ('U_PA', '1')]}


def test_owner_from_names_and_nets():
    got, unknown = cap_owner.owners(NETS, {'GND'}, {'C_RET': None})
    assert {c: o.chip for c, o in got.items()} == {'C_5V_OUT': 'U_5V', 'C_PA_10U': 'U_PA', 'C_A3V3_IN': 'U_A3V3',
                                                   'C_A3V3_IN_ADC': 'U_A3V3_ADC', 'C_7': 'U_PA'}
    assert unknown == ['C_9']                                   # five chips on its rail: said, not guessed
    assert cap_owner.spots(NETS, 'C_PA_10U', got['C_PA_10U'], {'GND'}) == [('U_PA', '6')]


def test_stated_owner_wins_and_is_checked():
    got, unknown = cap_owner.owners(NETS, {'GND'}, {'C_9': 'U_PA.6', 'C_RET': None})
    assert got['C_9'] == ('U_PA', '6', 'stated') and not unknown
    for wrong in ({'C_9': 'U_NO'}, {'C_9': 'U_PA.3'}, {'C_77': 'U_PA'}):
        with pytest.raises(ValueError):
            cap_owner.owners(NETS, {'GND'}, wrong)


def board(tmp_path, x, field=''):
    """U_A at 5, U_B at 30, each with a capacitor beside it but C_B_1, which stands at x"""
    d = Draw()
    two = [('1', -.5, 0, .5, .5, 'VCC'), ('2', .5, 0, .5, .5, 'GND')]
    for r, u in (('U_A', 5), ('U_B', 30)):
        d.part(r, u, 10, [('1', 0, 0, .5, .5, 'VCC'), ('2', 1, 0, .5, .5, 'GND'), ('3', 2, 0, .5, .5, 'X')])
    d.part('C_B_0', 30, 11, two).part('C_B_1', x, 12, two)
    if field:
        d.part('C1', 5, 14, two)
        d.body[-1] = d.body[-1].replace('(property "Value"', f'(property "Owner" "{field}") (property "Value"')
    return d.save(tmp_path / 'a.kicad_pcb')


def test_capacitor_standing_at_another_chip_is_found(tmp_path):
    c = Check(board(tmp_path, 6))
    assert not list(c.capacitor())                              # every pin has some capacitor: that check is content
    assert [f.key for f in c.cap_owner()] == ['C_B_1']
    assert not list(Check(board(tmp_path, 31)).cap_owner())


def test_owner_field_of_a_kicad_footprint(tmp_path):
    f = list(Check(board(tmp_path, 31, 'U_B.1')).cap_owner())
    assert [q.key for q in f] == ['C1'] and 'U_B.1' in f[0].text
