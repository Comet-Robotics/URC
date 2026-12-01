## Installation & Setup:

First, ensure you have navigated into this directory.
Your terminal should show `/<...>/URC/ConvertGeoTiff$`


Install submodules:
```
git submodule update --init --recursive
```

Install Python:
```
sudo apt update && sudo apt install python3-full python3-pip
```

Create and initialize environment (while inside this folder)

```
python3 -m venv .venv
source .venv/bin/activate
```
You should now see `(.venv)` in your terminal. 

Example:
```
(.venv)  danwa@LAPTOP: ~/URC/ConvertGeoTiff$
```

Install dependencies
```
pip install -r requirements.txt
```


## Usage:
Ensure your terminal is in the `/URC/ConvertGeoTiff` directory.
To convert a GeoTiff file into a mesh and save it, run the following command:
```
python convert_tiff.py -s <path_to_tiff_file> -r -o <path_for_saved_mesh>
```
## Batch Processing:
Multiple files can be processed at once. Beware, this might take a while (in my testing, each tif file took ~38 seconds to process and save)
To process a batch, pass the directory of the files you want to process with `--source`, and the directory you want to output to with `--save`
Then, add the batch flag `--batch`, or `-b`
The full command is:
```
python convert_tiff.py -s <source_directory> -b -o <output_directory>
```

Command line options:
```
    --source / -s <path_to_tiff_file_or_dir> : Specify the path to the GeoTIFF file or directory containing GeoTIFF files (batch processing).
    --batch / -b : Process all GeoTIFF files in the specified directory.
    --render / -r : Render the generated mesh.
    --save <path_to_save> / -o <path_to_save> : Save the generated mesh(es) at this path.
```



Meshes are created using Open3D. Output format is inferred from file extension.

Supported output file types:
- ply
- stl
- obj
- off
- gltf
- glb
- fbx


### Known Issues:
- Windows 10 WSL users may see an driver error when trying to render the mesh. In my testing, this did not cause a crash and can be safely ignored.