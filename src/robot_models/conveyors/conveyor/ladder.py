"""A belt driven through a drum: the conveyor that carries parcels past an arm, as a ladder of models (PEP 0004).

The ladder climbs from an ideal belt (the drum's turns become belt travel, a rigid mass moves under a force) through
friction on the belt, the belt's stretch between drum and load (where the moving mass splits into the drive side's and
the load side's), and friction that grows with the belt's distance, to a grey-box residual and a black-box network. Its
models are numbered by the actuator's layers (sim2real's decision, the same M2 and M3 friction models, here as forces on
the belt); there is no M1 because the type has no Datasheet class yet.

Spec: PEP 0004 §5.12 and §6.11.
"""

from __future__ import annotations

from robot_models import references
from robot_models.ladder import Alias, DeploymentOnly, Ladder, Parameter, Rung, Wear

# --- vocabulary, grouped by the rung that first reads it -------------------------------------------------------------

VOCABULARY = (
    # M0.ideal: the drum turns the motor's rotation into belt travel; one rigid mass moves
    Parameter(
        name="drum_radius", unit="m",
        definition="Radius of the drive drum the belt wraps.",
    ),
    Parameter(
        name="gear_ratio", unit="",
        definition="Motor turns per drum turn.",
    ),
    # M0.ideal, read when stated (PEP 0006): the belt's size and speed, what a generic conveyor is set by
    Parameter(
        name="belt_length", unit="m",
        definition="Length of the belt's carrying run, drum centre to drum centre.",
    ),
    Parameter(
        name="belt_width", unit="m",
        definition="Width of the belt.",
    ),
    Parameter(
        name="max_belt_speed", unit="m/s",
        definition="The highest belt speed the conveyor is rated or set to run at.",
    ),
    Parameter(
        name="moving_mass", unit="kg",
        definition="The moving mass referred to the belt: belt, drum and reflected rotor.",
    ),
    # M2.coulomb_viscous
    Parameter(
        name="coulomb_friction", unit="N",
        definition="Coulomb friction force on the belt: the constant force that opposes its motion.",
    ),
    Parameter(
        name="viscous_friction", unit="N·s/m",
        definition="Viscous friction coefficient on the belt.",
    ),
    # M3.stribeck
    Parameter(
        name="breakaway_force", unit="N",
        definition="Static friction on the belt: the force that starts it moving from rest.",
    ),
    Parameter(
        name="stribeck_velocity", unit="m/s",
        definition="Belt speed over which friction falls from breakaway_force to coulomb_friction.",
    ),
    # M4.stretch
    Parameter(
        name="stretch_stiffness", unit="N/m",
        definition="The belt's stiffness along its length, between drum and load.",
    ),
    Parameter(
        name="stretch_damping", unit="N·s/m",
        definition="Damping of the belt's stretch between drum and load.",
    ),
    Parameter(
        name="drum_mass", unit="kg",
        definition=("The drive side's mass referred to the belt, read from M4: the drum and the reflected rotor; "
                    "moving_mass less drum_mass moves with the load."),
    ),
    # M4.wear
    Parameter(
        name="friction_growth", unit="N/km",
        definition=("How fast the friction level grows per kilometre of belt travel (idlers and slider bed wearing); "
                    "breakaway_force and coulomb_friction grow together."),
    ),
)

# --- the rungs, M0 upward --------------------------------------------------------------------------------------------

# WHY belt distance: idlers and the slider bed wear with the belt's travel, not its hours (M4.wear).
BELT_DISTANCE = "belt distance"
KILOMETRES = "km"

RUNGS = (
    Rung(
        level=0,
        name="ideal",
        title="An ideal belt: kinematics and a rigid mass",
        base=None,
        adds=("drum_radius", "gear_ratio", "moving_mass"),
        # WHY optional (PEP 0006): no equation of the belt needs its size, but a generic conveyor is set by its length,
        # width and speed (Zach, 2026-11-30: "the thing you can customize the length etc."), and a cell reads them
        optional=("belt_length", "belt_width", "max_belt_speed"),
        equation="x = θ_motor·drum_radius/gear_ratio; (moving_mass + load)·ẍ = F",
        references=(references.ZHANG_XIA_2011,),
        # WHY no M1 (PEP 0004 §5.12): rungs are numbered by the actuator's layers, and a datasheet rung needs a
        # Datasheet class, which the conveyor does not have yet.
        note="numbered by the actuator's layers (sim2real's decision); no M1: no Datasheet class yet.",
    ),
    Rung(
        level=2,
        name="coulomb_viscous",
        title="Coulomb and viscous friction on the belt",
        base="M0.ideal",
        adds=("coulomb_friction", "viscous_friction"),
        equation="F_f = coulomb_friction·sign(ẋ) + viscous_friction·ẋ",
        references=(references.ARMSTRONG_1994, references.ZHANG_XIA_2011),
    ),
    Rung(
        level=3,
        name="stribeck",
        title="Static friction (Stribeck)",
        base="M2.coulomb_viscous",
        adds=("breakaway_force", "stribeck_velocity"),
        # WHY the equation squares the Stribeck velocity ratio and has no exponent parameter (PEP 0004 §5.12): no
        # conveyor source (sim2real's conveyor card, robotparts' stribeck rung it points at) states an exponent, so it
        # is held at the actuator's default of 2 instead of being an optional parameter as in the actuator's
        # M3.stribeck.
        equation=("F_f = (coulomb_friction + (breakaway_force − coulomb_friction)·exp(−(|ẋ|/stribeck_velocity)²))"
                  "·sign(ẋ) + viscous_friction·ẋ"),
        references=(references.ARMSTRONG_1994,),
        note="the actuator's M3.stribeck as forces on the belt.",
    ),
    Rung(
        level=4,
        name="stretch",
        title="Belt stretch: drum and load as two masses",
        base="M3.stribeck",
        adds=("stretch_stiffness", "stretch_damping", "drum_mass"),
        # WHY drum_mass splits moving_mass rather than adding to it: M0's moving_mass already counts the drum and the
        # reflected rotor, so a drum mass on top of it would count the drum twice.
        equation=("drum: drum_mass·ẍ_d = gear_ratio·τ/drum_radius − stretch_stiffness·(x_d − x_l) "
                  "− stretch_damping·(ẋ_d − ẋ_l); load: (moving_mass − drum_mass + load)·ẍ_l = the same "
                  "stretch force − F_f"),
        references=(references.SPONG_1987, references.HE_2017),
        note="M4 splits moving_mass: drum_mass on the drive side of the stretch, the rest moves with the load.",
    ),
    Rung(
        level=4,
        name="wear",
        title="Friction that grows with belt distance",
        base="M4.stretch",
        adds=("friction_growth",),
        # WHY both levels at one rate: growing coulomb_friction alone would pass breakaway_force and turn M3's Stribeck
        # term negative (friction rising with speed, no static peak); the drop between them stays as fitted.
        wears=(
            Wear(parameter="breakaway_force", usage=BELT_DISTANCE, usage_unit=KILOMETRES, law="linear",
                 rate="friction_growth"),
            Wear(parameter="coulomb_friction", usage=BELT_DISTANCE, usage_unit=KILOMETRES, law="linear",
                 rate="friction_growth"),
        ),
        equation=("breakaway_force and coulomb_friction both grow by friction_growth·s "
                  "(the Stribeck drop stays)"),
        references=(references.LU_MEEKER_1993, references.ZHANG_XIA_2011),
    ),
    Rung(
        level=6,
        name="residual",
        title="Grey-box residual on M4.wear",
        base="M4.wear",
        kind="residual",
        equation=("M4.wear + an MLP residual drive force from 3 samples of belt speed error, belt speed and "
                  "motor current"),
        references=(references.NGUYEN_TUONG_2010, references.ZENG_2020),
    ),
    Rung(
        level=7,
        name="learned",
        title="Black-box network",
        base=None,
        kind="learned",
        equation="an MLP over 3 samples of position error and belt speed → drive force",
        references=(references.HWANGBO_2019, references.HWANGBO_2019_ARXIV),
    ),
)

# --- other names for the same quantities ------------------------------------------------------------------------------

ALIASES = (
    Alias(name="drum_radius_m", canonical="drum_radius"),
    Alias(name="belt_length_m", canonical="belt_length"),
    Alias(name="belt_width_m", canonical="belt_width"),
    Alias(name="drum_radius_mm", canonical="drum_radius", unit="mm"),
    Alias(name="moving_mass_kg", canonical="moving_mass"),
    Alias(name="coulomb_n", canonical="coulomb_friction"),
    Alias(name="viscous_n_s_m", canonical="viscous_friction"),
    Alias(name="static_n", canonical="breakaway_force"),
    Alias(name="stretch_stiffness_n_m", canonical="stretch_stiffness"),
    Alias(name="stretch_damping_n_s_m", canonical="stretch_damping"),
    Alias(name="coulomb_growth_n_per_km", canonical="friction_growth"),
)

# --- what a deployment sets, not the type ----------------------------------------------------------------------------

DEPLOYMENT = (
    DeploymentOnly(
        name="load_mass_kg", role="assembly",
        why="The parcels on the belt: the deployment's.",
    ),
    DeploymentOnly(
        name="encoder_counts_per_m", role="config",
        why="Derived from the encoder, the ratio and the drum radius.",
    ),
)

LADDER = Ladder(
    type="conveyor",
    title="A belt driven through a drum.",
    vocabulary=VOCABULARY,
    rungs=RUNGS,
    aliases=ALIASES,
    deployment=DEPLOYMENT,
)
