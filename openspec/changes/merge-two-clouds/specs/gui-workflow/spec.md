## ADDED Requirements

### Requirement: The merge starts from the Point cloud menu
The window SHALL offer "Merge cloud..." in the toolbar's Point cloud menu, with a dialog that stays open while tabs are switched, and a preview that is saved or discarded.

#### Scenario: One result open
- **WHEN** fewer than two results are open
- **THEN** the item is grey and says why

#### Scenario: Scan processing
- **WHEN** a scan is being processed
- **THEN** the merge waits and goes on after it
