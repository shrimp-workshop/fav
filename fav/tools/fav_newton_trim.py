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
    # 1. Each row gives the mass change in kg and its x, y, z position in
    # metres relative to base_link. A negative mass change removes ballast.
    rows = np.asarray(changes, dtype=float)
    if rows.ndim != 2 or rows.shape[1] != 4 or not np.isfinite(rows).all():
        raise ValueError('Each ballast change needs four finite numbers: kg x y z')

    # 2. Select only the hull in the expanded URDF. The stock hull's centre
    # of mass is at the link origin, so its initial mass moment is zero.
    robot = ET.fromstring(description)
    base = vehicle + '/base_link'
    inertial = robot.find(f"link[@name='{base}']/inertial")
    if inertial is None or inertial.find('origin') is not None:
        raise ValueError('Ballast changes require the centred FAV base inertia')

    # 3. Add the signed mass changes to the hull mass. The gripper's mass
    # stays on its own links and must not be added here a second time.
    mass = inertial.find('mass')
    old = float(mass.get('value'))
    new = old + rows[:, 0].sum()
    if new <= 0:
        raise ValueError('Ballast would leave a nonpositive hull mass')
    # Sum (mass change * position) for each axis and divide by the new
    # hull mass to get the new centre of mass in base_link coordinates.
    centre = rows[:, 0] @ rows[:, 1:] / new

    # 4. Rebuild the symmetric 3x3 inertia tensor (kg m^2) about the link
    # origin. URDF stores just the six independent entries.
    inertia = inertial.find('inertia')
    terms = [('ixx', 0, 0), ('iyy', 1, 1), ('izz', 2, 2),
             ('ixy', 0, 1), ('ixz', 0, 2), ('iyz', 1, 2)]
    tensor = np.zeros((3, 3))
    for key, i, j in terms:
        tensor[i, j] = tensor[j, i] = float(inertia.get(key))

    # 5. Treat each ballast change as a point mass about that same origin.
    # _shift(row[1:]) gives the inertia of 1 kg at (x, y, z). Multiplying
    # by row[0] adds or removes that mass's contribution to the tensor.
    for row in rows:
        tensor += row[0] * _shift(row[1:])

    # 6. URDF needs inertia about the new centre of mass. By the parallel
    # axis theorem, the tensor about the link origin includes an extra
    # term for the offset of the entire hull. Subtract that term once.
    tensor -= new * _shift(centre)

    # 7. The principal moments are sorted smallest to largest. All must
    # be positive and the largest cannot exceed the sum of the other two.
    a, b, c = np.linalg.eigvalsh(tensor)
    if a <= 0 or a + b < c:
        raise ValueError('Ballast changes produce a nonphysical hull inertia')

    # 8. Write the new mass, centre and six inertia entries back into
    # <link name=".../base_link"><inertial> in the in-memory URDF.
    mass.set('value', str(float(new)))
    ET.SubElement(inertial, 'origin', xyz=' '.join(map(str, centre)))
    for key, i, j in terms:
        inertia.set(key, str(float(tensor[i, j])))

    # 9. Internal ballast changes weight but leaves displaced volume fixed.
    # HIPPO computes lift as mass * compensation * 9.81. Scaling the hull
    # factor by old / new keeps lift constant at the same point on the hull.
    matches = [p for p in robot.findall("gazebo/plugin[@filename='buoyancy']/buoyancy")
               if p.findtext('link_name') == base]
    if len(matches) != 1:
        raise ValueError('Expected one HIPPO hull buoyancy plugin')
    factor = matches[0].find('compensation')
    factor.text = str(float(factor.text) * old / new)
    return ET.tostring(robot, encoding='unicode')


def configure_ballast(description, vehicle, setting, custom_pose=False):
    """Use the verified preset only on the standard mount, or accept explicit deltas."""
    # 'auto' selects a fixed preset for the standard mount. A custom mount
    # skips that preset. Explicit rows replace the preset for either mount.
    setting = setting.strip().lower()
    if setting == 'off' or (setting == 'auto' and custom_pose):
        return description
    if setting == 'auto':
        return apply_ballast(description, vehicle)
    changes = [tuple(map(float, s.split())) for s in setting.split(',')]
    return apply_ballast(description, vehicle, changes)
