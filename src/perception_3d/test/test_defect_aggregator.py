import pytest
from perception_3d.defect_aggregator import DefectRegistry, DefectRecord


def test_adds_first_detection():
    registry = DefectRegistry(dedup_radius=0.5)
    registry.add('corrosion', (1.0, 2.0, 3.0), 'visual')
    assert len(registry) == 1


def test_deduplicates_nearby_detection():
    registry = DefectRegistry(dedup_radius=0.5)
    registry.add('corrosion', (1.0, 2.0, 3.0), 'visual')
    registry.add('rust', (1.1, 2.0, 3.0), 'visual')  # 0.1m away — duplicate
    assert len(registry) == 1


def test_keeps_distant_detection():
    registry = DefectRegistry(dedup_radius=0.5)
    registry.add('corrosion', (1.0, 2.0, 3.0), 'visual')
    registry.add('rust', (5.0, 2.0, 3.0), 'visual')  # 4m away — new defect
    assert len(registry) == 2


def test_mixed_sources_deduplicated():
    registry = DefectRegistry(dedup_radius=0.5)
    registry.add('corrosion', (1.0, 2.0, 3.0), 'visual')
    registry.add('geometric_deformation', (1.0, 2.0, 3.0), 'geometric')
    assert len(registry) == 1  # same location = deduplicated


def test_to_dict_list_contains_correct_fields():
    registry = DefectRegistry(dedup_radius=0.5)
    registry.add('corrosion', (1.0, 2.0, 3.0), 'visual')
    records = registry.to_dict_list()
    assert len(records) == 1
    assert records[0]['defect_type'] == 'corrosion'
    assert records[0]['source'] == 'visual'
    assert abs(records[0]['x'] - 1.0) < 1e-6