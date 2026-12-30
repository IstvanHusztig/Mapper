# cloud-merge Specification

## Purpose
Merging the clouds of two results into one map from two tie points marked in each, for a place that was recorded in two separate walks.

## Requirements

### Requirement: Two clouds are merged from marked spots
The system SHALL place a second result's cloud in a first one's map from two pairs of tie points, as one rigid piece, and SHALL leave both results unchanged.

#### Scenario: Spots marked roughly
- **WHEN** the marked tie points are up to 0.3 m off the same place in both clouds
- **THEN** the clouds are aligned by their surfaces, not by the marks

#### Scenario: Pairs that do not fit
- **WHEN** the distances between the two tie points differ by more than 1 m between the clouds
- **THEN** the merge is not made and the pairs are named as the cause

#### Scenario: Clouds that do not lie on each other
- **WHEN** the fit from the pairs as marked does not lay the second cloud on the first
- **THEN** the merge is refused with an error that asks to check the pairs, and no other pairing is tried

#### Scenario: A direction the surfaces do not hold
- **WHEN** the shared surfaces do not hold the position along a direction
- **THEN** the preview says so before the result can be saved

### Requirement: A merged result is a normal result
The system SHALL save a merge as a result folder that opens, is marked, exported and merged again like any other, and that names both sources and the transform.

#### Scenario: Merging a merged result
- **WHEN** a merged result and a third one are merged
- **THEN** the new result holds all three clouds, the times of each after those before it
