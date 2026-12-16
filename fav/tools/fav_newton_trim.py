"""Apply signed changes to the ballast already included in the FAV hull."""
import xml.etree.ElementTree as ET

import numpy as np


# kg, x forward, y port, z up (m). The four positions are model assumptions.
# Remove 187.5 g forward starboard and 100 g forward port, return 43 g aft.
ANGLED_NEWTON = (
    (-0.1875, 0.15, -0.18, -0.104),
    (-0.1000, 0.15, 0.18, -0.104),
    (0.0215, -0.15, -0.18, -0.104),
    (0.0215, -0.15, 0.18, -0.104),
)


def _shift(xyz):
    """Parallel-axis term for one kilogram."""
    return np.dot(xyz, xyz) * np.eye(3) - np.outer(xyz, xyz)


def apply_ballast(description, vehicle, changes=ANGLED_NEWTON):
    """Update a centred hull's mass properties without changing its displacement.

    Each change is a signed mass and a position in the base link. Negative
    entries remove internal ballast. The stock hull has no separate weights.
    """
    rows = np.asarray(changes, dtype=float)
    if rows.ndim != 2 or rows.shape[1] != 4 or not np.isfinite(rows).all():
        raise ValueError('Each ballast change needs four finite numbers: kg x y z')
    robot = ET.fromstring(description)
    base = vehicle + '/base_link'
    inertial = robot.find(f"link[@name='{base}']/inertial")
    if inertial is None or inertial.find('origin') is not None:
        raise ValueError('Ballast changes require the centred FAV base inertia')
    mass = inertial.find('mass')
    old = float(mass.get('value'))
    new = old + rows[:, 0].sum()
    if new <= 0:
        raise ValueError('Ballast would leave a nonpositive hull mass')
    centre = rows[:, 0] @ rows[:, 1:] / new
    inertia = inertial.find('inertia')
    terms = [('ixx', 0, 0), ('iyy', 1, 1), ('izz', 2, 2),
             ('ixy', 0, 1), ('ixz', 0, 2), ('iyz', 1, 2)]
    tensor = np.zeros((3, 3))
    for key, i, j in terms:
        tensor[i, j] = tensor[j, i] = float(inertia.get(key))
    for row in rows:
        tensor += row[0] * _shift(row[1:])
    tensor -= new * _shift(centre)
    a, b, c = np.linalg.eigvalsh(tensor)
    if a <= 0 or a + b < c:
        raise ValueError('Ballast changes produce a nonphysical hull inertia')
    mass.set('value', str(float(new)))
    ET.SubElement(inertial, 'origin', xyz=' '.join(map(str, centre)))
    for key, i, j in terms:
        inertia.set(key, str(float(tensor[i, j])))

    # HIPPO uses mass * compensation * 9.81. Its origin is link-relative.
    matches = [p for p in robot.findall("gazebo/plugin[@filename='buoyancy']/buoyancy")
               if p.findtext('link_name') == base]
    if len(matches) != 1:
        raise ValueError('Expected one HIPPO hull buoyancy plugin')
    factor = matches[0].find('compensation')
    factor.text = str(float(factor.text) * old / new)
    return ET.tostring(robot, encoding='unicode')


def configure_ballast(description, vehicle, setting, custom_pose=False):
    """Use the verified preset only on the standard mount, or accept explicit deltas."""
    setting = setting.strip().lower()
    if setting == 'off' or (setting == 'auto' and custom_pose):
        return description
    if setting == 'auto':
        return apply_ballast(description, vehicle)
    changes = [tuple(map(float, s.split())) for s in setting.split(',')]
    return apply_ballast(description, vehicle, changes)
