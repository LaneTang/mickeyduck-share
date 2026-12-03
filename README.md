# MickeyDuck share

Shared checklists, walking-demo roadmap, printable parts and hardware references.

- [Print and hardware checklist](CHECKLIST.md)
- [Walking-demo roadmap](ROADMAP.md)
- [Hardware baseline](HARDWARE.md)
- [Printable models](to%20Print/)
- [Datasheets](datasheets/)
- [Replica BOM and purchase links](references/REPLICA_BOM.md)

## Sync edits

Edit **CHECKLIST.md in this folder**, save, then double-click **sync.command** in Finder. Or run `./sync.command` from this directory. It commits changes in this repository, pulls GitHub updates with rebase, and pushes your changes. GitHub authentication is required on each computer used to sync.

Run `git pull --ff-only` before editing to pick up teammates' updates. If sync reports a conflict, your local commit is retained; resolve the conflicting changes before retrying. File deletions in this folder are included in sync.

The checklist and notes here are the shared copies. Editing the separate Hardware or Obsidian copies does not automatically update this repository.

## Printable parts and attribution

The STL files are single-copy models; required quantities are in the checklist. Original MicroDuck geometry derives from Pollen Robotics and the replica CAD by 机械行者Robo, hosted by [fanhao375/microduck-replica-cad](https://github.com/fanhao375/microduck-replica-cad), source commit `2dd453f467af0469afb10a042f3cc02accc59bf3`. Those original models and derivatives retain [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/) attribution, noncommercial and share-alike terms.

IDs 32–34 are separately generated experimental two-ring plain-bearing models, not ball bearings or validated replacements. Each STL contains two rings for one assembly. Print one assembly first and check fit, retention and free movement before making the full quantity. Metal ball bearings remain the intended final solution.

Manufacturer datasheets retain their respective publishers' ownership. Project adaptation notes describe the planned configuration and do not establish completed hardware validation.
