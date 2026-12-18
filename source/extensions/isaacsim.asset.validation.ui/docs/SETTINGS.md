```{csv-table}
**Extension**: {{ extension_version }},**Documentation Generated**: {sub-ref}`today`
```

# Settings

### exts."isaacsim.asset.validation.ui".docsUrl
- **Default Value**: "https://nvidia.github.io/simready-foundation/2026.06.0"
- **Description**: Base URL for the "Open requirement docs" button. Relative requirement documentation paths are appended under a ``capabilities`` root.

### exts."isaacsim.asset.validation.ui".profileFilter
- **Default Value**: [
  "Assembly",
  "Material",
  "NuRec",
  "Open-Taxonomy-ADE20K",
  "Open-Taxonomy-COCO",
  "Open-Taxonomy-Cityscapes",
  "Open-Taxonomy-ImageNet1K",
  "Open-Taxonomy-PascalVOC",
  "Open-Taxonomy-SUNRGBD",
  "Package",
  "Package-Candidate",
  "Package-NoBOM"
]
- **Description**: Profile IDs excluded from the searchable profile picker. Set to [] to make every bundled profile available in the attached search results.

## exts."isaacsim.asset.validation.ui".profileNames."Robot-Body"
- **Default Value**: "Robot Assets"
- **Description**: Optional display-name overrides keyed by profile ID. Unlisted IDs use the generated pretty name.

## exts."isaacsim.asset.validation.ui".profileNames."Robotics-Prop"
- **Default Value**: "Props"
- **Description**: Display-name override for the robotics prop profile.
