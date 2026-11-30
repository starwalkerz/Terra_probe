"""
terra_probe.domains
===================
Civilian domain annotations. Concrete domain modules self-register on import.
"""

from ._common import (
    CIVILIAN_SCOPE_NOTICE,
    DOMAIN_REGISTRY,
    Domain,
    DomainResult,
    ParamSpec,
    get_domain,
    list_domains,
    register_domain,
    check_layer,
    normalize_clip,
    normalize_minmax,
    safe_divide,
    slope_from_dem,
    stamp_provenance,
)
from .user_defined import UserDefinedDomain
from .forestry_harvester import ForestryHarvesterDomain
from .agroforestry_ugv import AgroforestryUgvDomain
from .peatland_survey import PeatlandSurveyDomain
from .solar_farm_patrol import SolarFarmPatrolDomain

__all__ = [
    "CIVILIAN_SCOPE_NOTICE",
    "DOMAIN_REGISTRY",
    "Domain",
    "DomainResult",
    "ParamSpec",
    # Concrete domains
    "UserDefinedDomain",
    "ForestryHarvesterDomain",
    "AgroforestryUgvDomain",
    "PeatlandSurveyDomain",
    "SolarFarmPatrolDomain",
    # Registry / helpers
    "get_domain",
    "list_domains",
    "register_domain",
    "check_layer",
    "normalize_clip",
    "normalize_minmax",
    "safe_divide",
    "slope_from_dem",
    "stamp_provenance",
]