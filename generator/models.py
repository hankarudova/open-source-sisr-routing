"""
Instance JSON schema.

The field order defines the key order of the generated files, do not reorder.
"""

import json
from dataclasses import dataclass, asdict
from typing import Dict, List, Optional


@dataclass
class TimeWindow:
    Min: int
    Max: int


@dataclass
class Request:
    Id: int
    Pickup: int
    Delivery: int
    Score: int
    PickupTimeWindow: TimeWindow
    PickupServiceExpectation: int
    PickupServiceVariance: int
    DeliveryTimeWindow: TimeWindow
    DeliveryServiceExpectation: int
    DeliveryServiceVariance: int
    PalletSpaceExpectation: int
    PalletSpaceVariance: int


@dataclass
class Vehicle:
    Id: int
    StartLocation: int
    EndLocation: int
    CapacityVolume: int
    MaxDuration: int
    MaxDurationSoft: int
    EarliestStart: int
    LatestStart: int


@dataclass
class Instance:
    Meta: Dict
    Requests: List[Request]
    Vehicles: List[Vehicle]
    Coordinates: List[List[int]]
    # optional: the solver computes the Euclidean distances from Coordinates when they are missing
    DistanceMatrix: Optional[List[List[float]]] = None
    TimeMatrix: Optional[List[List[float]]] = None
    Name: str = ""

    def to_json(self):
        data = {key: value for key, value in asdict(self).items() if value is not None}
        return json.dumps(data, indent=2)
