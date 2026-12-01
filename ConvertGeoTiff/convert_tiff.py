import GeoTiffConverter.GeoTIFFConverter as tiff
import numpy as np
import sys
import os

def files_to_mesh(filename: str):
    print(f"Processing file: {filename}")
    try:
        file = tiff.TiffFile(filename)
    except Exception as e:
        print(f"Error occurred while reading the file: {e}")
        sys.exit(1)
    pcd = tiff.Solids.TiffPc.fromTiffFile(file)
    mesh = tiff.Solids.TiffMesh.fromTiffPc(pcd)
    return mesh

def save_mesh(mesh, filename: str):
    print(f"Saving mesh to: {filename}")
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
        python main.py [--source / -s path_to_tiff_file_or_dir] [--batch / -b] [--render / -r] [--save <path_to_save> / -o <path_to_save>]
    Options:    
        --source / -s <path_to_tiff_file_or_dir> : Specify the path to the GeoTIFF file or directory containing GeoTIFF files (batch processing).
        --batch / -b : Process all GeoTIFF files in the specified directory.
        --render / -r : Render the generated mesh.
        --save <path_to_save> / -o <path_to_save> : Save the generated mesh(es) at this path.
    """
    if "--help" in sys.argv or "-h" in sys.argv:
                print("Usage: python main.py [--source / -s path_to_tiff_file_or_dir] [--batch / -b] [--render / -r] [--save <path_to_save> / -o <path_to_save>]")
                print("\nOptions:")
                print("  --source / -s <path_to_tiff_file_or_dir> : Specify the path to the GeoTIFF file or directory containing GeoTIFF files (batch processing).")
                print("  --batch / -b                               : Process all GeoTIFF files in the specified directory.")
                print("  --render / -r                              : Render the generated mesh.")
                print("  --save <path_to_save> / -o <path_to_save>  : Save the generated mesh(es) at this path.")
                print("  --format <format>                          : Specify the format for saving the mesh (e.g., 'obj', 'ply'). Default is 'obj'.")
                print("  --help / -h                                : Show this message.")
                sys.exit(0)
    
    if not ("--source" in sys.argv or "-s" in sys.argv):
        print("Usage: python main.py [--source / -s path_to_tiff_file_or_dir] [--batch / -b] [--render / -r] [--save <path_to_save> / -o <path_to_save>]")
        sys.exit(1)
    else:
        save_format = "obj"
        source_index = sys.argv.index("--source") if "--source" in sys.argv else sys.argv.index("-s")
        src_path = sys.argv[source_index + 1]

        if "--format" in sys.argv:
            format_index = sys.argv.index("--format")
            save_format = sys.argv[format_index + 1].lower()
            if save_format not in ["obj", "ply", "stl", "off", "gltf", "glb", "fbx"]:
                print(f"Unsupported format '{save_format}'. Supported formats are: obj, ply, stl, off, gltf, glb, fbx.")
                sys.exit(1)


        if "--batch" in sys.argv or "-b" in sys.argv:
            
            if not os.path.isdir(src_path):
                print(f"The specified path '{src_path}' is not a directory.")
                sys.exit(1)

            print(f"Processing {len(os.listdir(src_path))} files in directory: {src_path}")
            processed_files = 0
            for filename in os.listdir(src_path):
                processed_files += 1
                print(f"[File {processed_files}/{len(os.listdir(src_path))}]")

                if filename.lower().endswith(".tif") or filename.lower().endswith(".tiff"):
                    full_path = os.path.join(src_path, filename)
                    mesh = files_to_mesh(full_path)

                    if "--render" in sys.argv or "-r" in sys.argv:
                        render_mesh(mesh)

                    if "--save" in sys.argv or "-o" in sys.argv:
                        save_index = sys.argv.index("--save") if "--save" in sys.argv else sys.argv.index("-o")
                        save_path = sys.argv[save_index + 1]
                        
                        save_mesh(mesh, os.path.join(save_path, f"{os.path.splitext(filename)[0]}.{save_format}"))
            print("----------------------\nBatch processing completed!")
            print(f"\nFiles saved to the {save_path}." if "--save" in sys.argv or "-o" in sys.argv else "No files were saved.")
        
        else:
            mesh = files_to_mesh(src_path)

            if "--render" in sys.argv or "-r" in sys.argv:
                render_mesh(mesh)

            if "--save" in sys.argv or "-o" in sys.argv:
                save_index = sys.argv.index("--save") if "--save" in sys.argv else sys.argv.index("-o")
                save_path = sys.argv[save_index + 1]
                save_mesh(mesh, save_path)

        # Default to just rendering the mesh
        if not ("--render" in sys.argv or "-r" in sys.argv) and not ("--save" in sys.argv or "-o" in sys.argv):
            render_mesh(mesh)
            

    