# DAE to OBJ Batch Conversion

## Which Tool Is More Suitable?

For this repository and for URDF mesh conversion, `assimp` is the better default choice.

- `assimp` is lighter and more focused on format conversion.
- `assimp` is easier to script for batch jobs.
- `meshlabserver` is more useful when you also need mesh cleanup, simplification, or filter pipelines.

Use `meshlabserver` only if you already rely on MeshLab or need its processing features.

## Files

- `convert_dae_to_obj.py`: recursively converts all `.dae` files in an input directory to `.obj`.
- Output keeps the same relative directory structure under the output directory.

## Requirements

Install one of these tools and make sure it is in `PATH`.

### Recommended: Assimp

```bash
sudo apt install assimp-utils
```

Check installation:

```bash
assimp version
```

### Optional: MeshLab

```bash
sudo apt install meshlab
```

Check installation:

```bash
meshlabserver -v
```

## Usage

Default backend is `assimp`.

```bash
python3 /home/rkz/code/legged_models/convert_dae_to_obj.py \
  --input-dir /home/rkz/code/legged_models/unitree_go2/dae \
  --output-dir /home/rkz/code/legged_models/unitree_go2/obj
```

Use MeshLab instead:

```bash
python3 /home/rkz/code/legged_models/convert_dae_to_obj.py \
  --input-dir /home/rkz/code/legged_models/unitree_go2/dae \
  --output-dir /home/rkz/code/legged_models/unitree_go2/obj \
  --backend meshlabserver
```

Preview without running:

```bash
python3 /home/rkz/code/legged_models/convert_dae_to_obj.py \
  --input-dir /home/rkz/code/legged_models/unitree_go2/dae \
  --output-dir /home/rkz/code/legged_models/unitree_go2/obj \
  --dry-run
```

Overwrite existing OBJ files:

```bash
python3 /home/rkz/code/legged_models/convert_dae_to_obj.py \
  --input-dir /home/rkz/code/legged_models/unitree_go2/dae \
  --output-dir /home/rkz/code/legged_models/unitree_go2/obj \
  --overwrite
```

## Notes

- OBJ usually preserves more useful data for URDF visualization than STL.
- STL is not recommended if you want to keep UVs, materials, or texture workflows.
- After conversion, you may still need to update URDF mesh paths from `*.dae` to `*.obj`.
