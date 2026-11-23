# Source and asset imports

Imported on 2026-11-18; sources are independent local copies, never links to donor environments.

- IsaacLab: local git archive of commit `18c7c58d7a6758b6119401945b881e21c8ec0392` from the existing IsaacLab repository. Kept its original internal layout.
- HumanoidArena: local git archive of commit `68479287a784a69be9ce6ad739311d2f11f75ef9`.
- curobo: tracked working-tree files at commit `824f063a55ecd0386c698347951e384f80dd7919`, plus independent git metadata for setuptools_scm. Preserved donor pyproject changes: exclude tests/build/dist from package discovery, uv hardlink preference. No donor .venv/build/cache copied.
- G1: original body descriptions and meshes copied from curobo assets into assets/vendor/g1.
- Revo2: original revo2_description copied into assets/vendor/revo2_description. Hand model is articulated; mount/TCP remain simulation calibration, not measured hardware calibration.
- Existing ScaleBFM, sam3 and GVHMR repositories were not moved, cloned again or modified.

Repository license files remain with imported source where provided. Asset availability does not establish additional redistribution rights. Model downloads and runtime readiness are reported separately; source presence is not successful model/simulation execution.

## SAM3 checkpoint — 2026-11-19

The user explicitly selected [ModelScope facebook/sam3](https://www.modelscope.cn/models/facebook/sam3/files) after anonymous Hugging Face access returned HTTP 401. The checkpoint is now at the user-selected [sam3.pt](/home/sia_luo/Project/agentic_robotics/third_party/sam3/pretrained_models/sam3.pt); project configuration follows this location without moving or redownloading it. It does not depend on a temporary cache.

- Pinned ModelScope file revision: `f8ee5d16d5c30d0e87b1d22cbd358ce97761df56`.
- Download URL: `https://www.modelscope.cn/api/v1/models/facebook/sam3/repo?Revision=f8ee5d16d5c30d0e87b1d22cbd358ce97761df56&FilePath=sam3.pt`.
- Actual byte count: `3,450,062,241`.
- Actual full-file SHA-256: `9999e2341ceef5e136daa386eecb55cb414446a00ac2b55eb2dfd2f7c3cf8c9e`.
- This matches the previously verified official HF artifact at revision `3c879f39826c281e95690f02c7821c4de09afae7`.
- ModelScope metadata labels the source `USER_UPLOAD`, creator `Cherrytest`, with organization display name “AI at Meta.” This does not independently prove Meta controls the mirror; byte identity with the official checkpoint is the verified claim.
- ModelScope license metadata is `other`; the repository supplies the SAM License, updated 2025-11-19. Its usage/redistribution conditions still apply; public download is not an unrestricted license or acceptance of the separate Isaac EULA.

The single bounded transfer used the authorized command-scoped proxy. No credentials were discovered, no login was performed, and TLS was not disabled. Temporary metadata/download verification files stay under tmp; this document retains the provenance needed for the formal model file. Actual local CUDA loading and one recorded RGB-frame inference subsequently passed after the project wrapper adopted upstream's BF16 autocast context. The first attempt exposed a BF16/FP32 mismatch; no upstream source was changed. Inference details and simulator readiness are recorded separately in [implementation status](/home/sia_luo/Project/agentic_robotics/docs/implementation_status.md).

## Authorized NAS motion subset — 2026-11-19

Nine CSV motions were copied from the user-designated NAS: four requested object/box motions and five nearby pickup/carry-transition candidates, not a recursive dataset copy. Independent formal copies and exact source/pre-conversion hashes are in [NAS provenance](/home/sia_luo/Project/agentic_robotics/data/source_motions/nas/nas_soma120_provenance.json). Earlier wording that six candidates were already local was inaccurate; these nine files are the verified restoration.

The matching conversion receipts, summary and exact converter release establish 120 Hz, world root XYZ in meters, root xyzw, explicit Unitree body29 SDK joint order in radians, and right-handed Z-up. The root-owned conversion-config file was inaccessible; no privilege or SSH trust changes were made. Its matching digest and accessible schema sources are recorded in the provenance. The donor code's MIT license is not asserted as the data license; dataset licensing remains unknown.

Project-owned cuRobo performed actual CUDA 14-link FK for all nine sources; the existing importer mapped names, converted xyzw to internal wxyz and resampled to 50 Hz. Numerical JSON/NPZ pairs are under [reference_motions](/home/sia_luo/Project/agentic_robotics/data/reference_motions), with `nas_soma120_` prefixes and `_fk14_unknown_support` suffixes. Formal files do not depend on temporary downloads or diagnostic scripts. No execution, support or object-contact semantics were invented, and none of these sources was added to the executable catalog. Numerical FK is not Isaac tracking or box-transport success.

## Official Arena simulation assets — 2026-11-19

The source is the [Google Drive release](https://drive.google.com/file/d/1TCa_aVRmFrZs_l4wlxkqanNebvDtChNk/view?usp=sharing) linked by the imported [HumanoidArena README](/home/sia_luo/Project/agentic_robotics/third_party/HumanoidArena/README.md). Its archive name is `humanoidarena_assets_isaaclab_twist2_g1_20260703_release_clean.zip`. The nested fetch script names a different Hugging Face asset source; that was not substituted for this transfer.

- Final size: `2,683,806,071` bytes after a newly user-authorized resume.
- Local full-file SHA-256: `d0a0c6be2e47ac9a3b161ec9ca11a9d67908ef755fe0fd96445404938376447b`. No independent publisher checksum was obtained; this is a fingerprint, not publisher-hash verification.
- All `1,406` ZIP entries passed CRC; expanded size is `3,930,987,680` bytes. The archive contained no duplicate paths, path escapes or symlink entries.
- Extracted directly into the original [Arena assets layout](/home/sia_luo/Project/agentic_robotics/third_party/HumanoidArena/isaaclab_twist2_g1/assets), with no upstream source edits or asset patches. Formal assets do not depend on the archive under tmp.
- The configured warehouse and exact box/shelf USD files are present. The shelf selected by the original task is the top-level flattened shelf USD, not its smaller nested wrapper.
- A lexical audit of the ASCII warehouse USD found 78 unique asset paths: 73 local paths exist, four MDLs refer to remote NVIDIA Isaac 4.5 material resources, and `OmniPBR.mdl` requires Kit's MDL search path. Binary box/shelf USD dependency closure still requires a real USD resolver; file presence does not prove visual or physics readiness.
- No license/notice/copyright-named file was found inside the extracted assets. The root repository's MIT license and nested simulator code's Apache-2.0 notice do not by themselves establish redistribution rights for all warehouse models, NVIDIA materials and textures. Asset licensing remains unresolved.

## NVIDIA Kit extension cache — 2026-11-19

The imported IsaacLab source identifies version 2.3.0 and targets Isaac Sim 5.1. The matching wheel is supplied by the [official NVIDIA package index](https://pypi.nvidia.com/isaacsim-extscache-kit/), not an alternate IsaacLab branch:

- [Official wheel](https://pypi.nvidia.com/isaacsim-extscache-kit/isaacsim_extscache_kit-5.1.0.0-cp311-none-manylinux_2_35_x86_64.whl): `isaacsim_extscache_kit-5.1.0.0-cp311-none-manylinux_2_35_x86_64.whl`.
- Actual size: `3,021,340,845` bytes.
- Official declared SHA-256 **and newly downloaded file SHA-256**: `82c0c43a4a8a62a37c82a6c32a489be6ac2fb52baf17041dcccb80295d94721f`.
- This bounded direct download completed with HTTP200 and passed both size and hash checks. TLS and checksum validation were not disabled.
- The earlier wheel-stub download computed a different digest and was rejected. That temporary artifact is no longer available, so its mismatch is not conclusively attributed to truncation.

Installation and actual Kit/physics startup are separate results, recorded in [implementation status](/home/sia_luo/Project/agentic_robotics/docs/implementation_status.md).
