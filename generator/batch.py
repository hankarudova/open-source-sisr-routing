"""Apply a single-file conversion to one file or to every file of a folder."""

import os

INPUT_EXTENSIONS = (".txt", ".json")


def _with_suffix(out_file, filename_suffix):
    """Insert the suffix before the extension (out.json + '_n' -> out_n.json)."""
    base, ext = os.path.splitext(out_file)
    return f"{base}{filename_suffix}{ext}"


def _single_output_file(input_path, output_path):
    """Output file for a single input file; output_path is a .json file name, anything else is a folder."""
    if output_path.lower().endswith(".json") and not os.path.isdir(output_path):
        return output_path
    name = os.path.splitext(os.path.basename(input_path))[0] + ".json"
    return os.path.join(output_path, name)


def _collect(input_path, output_path):
    """Pair every input file below input_path with its output file, keeping the folder structure."""
    pairs = []
    for root, _, files in os.walk(input_path):
        for file_name in sorted(files):
            if file_name.lower().endswith(INPUT_EXTENSIONS):
                in_file = os.path.join(root, file_name)
                rel_path = os.path.relpath(in_file, input_path)
                out_file = os.path.join(output_path, os.path.splitext(rel_path)[0] + ".json")
                pairs.append((in_file, out_file))
    return pairs


def process_file(in_file, out_file, processing_func):
    """Convert one file; processing_func maps the input path to the output JSON string."""
    out_dir = os.path.dirname(out_file)
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
    result_json = processing_func(in_file)
    # newline='\n' keeps the output byte-identical between Windows and Linux
    with open(out_file, "w", encoding="utf-8", newline="\n") as f:
        f.write(result_json)


def process_path(input_path, output_path, processing_func, filename_suffix='', label=''):
    """
    Convert a file, or recursively every .txt/.json file of a folder.

    Args:
        input_path: Input file or folder.
        output_path: Output file or folder.
        processing_func: Function that maps an input path to the output JSON string.
        filename_suffix: Suffix added before the output extension (e.g. '_n').
        label: Short tag prepended to each progress line (e.g. 'normal').

    Returns:
        Number of files written.
    """
    if not os.path.exists(input_path):
        raise ValueError(f"{input_path}: no such file or folder")

    if os.path.isfile(input_path):
        pairs = [(input_path, _single_output_file(input_path, output_path))]
    else:
        pairs = _collect(input_path, output_path)

    prefix = f"[{label}] " if label else ""
    if not pairs:
        print(f"{prefix}No .txt/.json files found in {input_path}", flush=True)
        return 0

    width = len(str(len(pairs)))
    for i, (in_file, out_file) in enumerate(pairs, start=1):
        out_file = _with_suffix(out_file, filename_suffix)
        # flush: the progress is followed live when the converters run as a subprocess
        print(f"{prefix}[{i:>{width}}/{len(pairs)}] {os.path.basename(in_file)} -> {os.path.basename(out_file)}",
              flush=True)
        process_file(in_file, out_file, processing_func)
    return len(pairs)
