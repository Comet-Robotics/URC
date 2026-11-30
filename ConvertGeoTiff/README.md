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
python convert_tiff.py <path_to_tiff_file> -r -s <path_for_saved_mesh>
```


Command line options:
```
    --help / -h                               : Displays usage and options
    --render / -r                             : Render and display the generated mesh.
    --save <path_to_save> / -s <path_to_save> : Save the generated mesh to a file.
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


#### TODO:
- Add batch conversion support