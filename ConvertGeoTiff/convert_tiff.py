import GeoTiffConverter.GeoTIFFConverter as tiff
import numpy as np
import sys

def files_to_mesh(filename: str):
    try:
        file = tiff.TiffFile(filename)
    except Exception as e:
        print(f"Error occurred while reading the file: {e}")
        sys.exit(1)
    pcd = tiff.Solids.TiffPc.fromTiffFile(file)
    mesh = tiff.Solids.TiffMesh.fromTiffPc(pcd)
    return mesh

def save_mesh(mesh, filename: str):
    try:
        mesh.save(filename)
    except Exception as e:
        print(f"Error occurred while saving the mesh: {e}")
        sys.exit(1)

def render_mesh(mesh):
    try:
        options = tiff.Solids.RenderOptions(mesh_color="y_coordinate")
        mesh.render(render_options=options)
    except Exception as e:
        print(f"Error occurred while rendering the mesh: {e}")
        sys.exit(1)


if __name__ == "__main__":

    """
    Usage:
        python main.py <path_to_tiff_file> [--render / -r] [--save <path_to_save> / -s <path_to_save>]
    Options:    
        --render / -r : Render the generated mesh.
        --save <path_to_save> / -s <path_to_save> : Save the generated mesh to a file.
    """
    if "--help" in sys.argv or "-h" in sys.argv:
                print("Usage: python main.py <path_to_tiff_file> [--render / -r] [--save <path_to_save> / -s <path_to_save>]")
                print("\nOptions:")
                print("  --render / -r                              : Render the generated mesh.")
                print("  --save <path_to_save> / -s <path_to_save>  : Save the generated mesh to a file.")
                print("  --help / -h                                : Show this message.")
                sys.exit(0)
    
    if len(sys.argv) < 2:
        print("Usage: python main.py <path_to_tiff_file> [--render / -r] [--save <path_to_save> / -s <path_to_save>]")
        sys.exit(1)
    else:
        filename = sys.argv[1]
        mesh = files_to_mesh(filename)

        if "--render" in sys.argv or "-r" in sys.argv:
            render_mesh(mesh)

        if "--save" in sys.argv or "-s" in sys.argv:
            save_index = sys.argv.index("--save") if "--save" in sys.argv else sys.argv.index("-s")
            save_filename = sys.argv[save_index + 1]
            save_mesh(mesh, save_filename)

        # Default to just rendering the mesh
        if not ("--render" in sys.argv or "-r" in sys.argv) and not ("--save" in sys.argv or "-s" in sys.argv):
            render_mesh(mesh)
            

    