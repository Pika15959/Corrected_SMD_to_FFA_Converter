import os
import struct
import sys
import tkinter as tk
from tkinter import filedialog

# Constants for the mathematical conversion
DIVISOR_1 = 0.00030518
DIVISOR_2 = 0.001534

# =====================================================================
# --- HELPER CLASSES FOR READING THE REFERENCE FFA ---
# =====================================================================
class BitstreamReader:
    def __init__(self, byte_data):
        self.data = byte_data
        self.byte_pos = 0
        self.bit_pos = 0

    def read_bits(self, num_bits):
        if self.byte_pos >= len(self.data): return 0
        byte_val = self.data[self.byte_pos]
        mask = (1 << num_bits) - 1
        result = (byte_val >> self.bit_pos) & mask
        self.bit_pos += num_bits
        if self.bit_pos >= 8:
            self.byte_pos += 1
            self.bit_pos -= 8
            if self.bit_pos > 0 and self.byte_pos < len(self.data):
                next_byte_val = self.data[self.byte_pos]
                overflow_mask = (1 << self.bit_pos) - 1
                result |= (next_byte_val & overflow_mask) << (num_bits - self.bit_pos)
        return result

def decode_mode3_timeline(data_stream, num_frames):
    if len(data_stream) < 2: return [0] * num_frames, 0
    block_size = struct.unpack_from('<H', data_stream, 0)[0]
    delta_payload_size = block_size - 2
    delta_bytes = data_stream[2 : 2 + delta_payload_size]
    timeline, accumulator, rle_counter, last_delta, byte_ptr = [], 0, 0, 0, 0

    for _ in range(num_frames):
        if rle_counter > 0:
            delta = last_delta
            rle_counter -= 1
        else:
            if byte_ptr >= len(delta_bytes): delta = last_delta
            else:
                b1 = delta_bytes[byte_ptr]
                byte_ptr += 1
                if b1 & 0x80: 
                    if not (b1 & 0x40): 
                        rle_count = b1 & 0x3F
                        delta = last_delta
                        rle_counter = rle_count
                    else: 
                        if byte_ptr < len(delta_bytes):
                            b2 = delta_bytes[byte_ptr]
                            byte_ptr += 1
                            val = ((b1 & 0x3F) | (b2 << 6))
                            delta = val - (1 << 14) if val & (1 << 13) else val
                        else: delta = 0
                else: 
                    val = b1 & 0x7F
                    delta = val - (1 << 7) if val & (1 << 6) else val
                last_delta = delta
        accumulator += delta
        timeline.append(accumulator)
    return timeline, block_size

def extract_reference_pose(filepath):
    print(f"\n > Extracting Reference Pose from: {os.path.basename(filepath)}")
    with open(filepath, 'rb') as f: data = f.read()

    # 1. Locate End Line and Bump Section
    end_line_offset = struct.unpack_from('<I', data, 0x0C)[0]
    bump_section_offset = struct.unpack_from('<I', data, end_line_offset + 16)[0]

    # 2. Get Chunk 1
    chunk_offset = struct.unpack_from('<I', data, bump_section_offset + 8)[0]
    num_frames = struct.unpack_from('<H', data, chunk_offset + 2)[0]
    num_bones = data[chunk_offset + 10]

    raw_ptr_flags = struct.unpack_from('<I', data, chunk_offset + 0x10)[0]
    raw_ptr_data = struct.unpack_from('<I', data, chunk_offset + 0x14)[0]

    flags_offset = chunk_offset + raw_ptr_flags + 8
    data_offset = chunk_offset + raw_ptr_data + 8

    flag_reader = BitstreamReader(data[flags_offset:data_offset])
    modes = [flag_reader.read_bits(2) for _ in range(num_bones * 9)]

    data_stream = data[data_offset:]
    data_stream_pos = 0
    reference_pose = {}
    attribute_names = ['rotX', 'rotY', 'rotZ', 'posX', 'posY', 'posZ', 'sclX', 'sclY', 'sclZ']

    # 3. Read first frame for all bones
    for bone_idx in range(num_bones):
        bone_data = {}
        for attr_idx in range(9):
            mode = modes[bone_idx * 9 + attr_idx]
            val = 0
            if mode == 3:
                timeline, block_size = decode_mode3_timeline(data_stream[data_stream_pos:], num_frames)
                val = timeline[0] if timeline else 0
                data_stream_pos += block_size
            elif mode == 2:
                val = struct.unpack_from('<h', data_stream, data_stream_pos)[0]
                data_stream_pos += 2
            elif mode == 1:
                val = 4096 if attr_idx >= 6 else 0
            
            if attr_idx < 3: # We only care about Rotations for our filter
                bone_data[attribute_names[attr_idx]] = val
        reference_pose[bone_idx] = bone_data
        
    print(f"   Successfully extracted idle anchor data for {num_bones} bones.")
    return reference_pose


# =====================================================================
# --- MATH FILTERS FOR ALIGNING SMD TO FFA ENGINE ---
# =====================================================================
def wrap_distance(a, b):
    """Shortest distance between two angles on a 4096-degree circle."""
    diff = (b - a) % 4096
    if diff > 2048: diff -= 4096
    return abs(diff)

def align_to_reference_pose(full_bone_data, reference_pose):
    print(" > Aligning SMD tracks to original game engine rotation constraints...")
    
    for bone_id, properties in full_bone_data.items():
        if bone_id in reference_pose:
            ref_rot = reference_pose[bone_id]
            smd_X, smd_Y, smd_Z = properties['rotX'], properties['rotY'], properties['rotZ']
            
            if not smd_X or not smd_Y or not smd_Z: continue

            # --- STEP A: Euler Aliasing (Axis Flip) ---
            # Measure how far the Blender coordinates are from the Engine coordinates
            dist_normal = (wrap_distance(smd_X[0], ref_rot['rotX']) + 
                           wrap_distance(smd_Y[0], ref_rot['rotY']) + 
                           wrap_distance(smd_Z[0], ref_rot['rotZ']))
            
            # Calculate the inverted Euler representation (180 deg = 2048)
            flip_X = smd_X[0] + 2048
            flip_Y = 2048 - smd_Y[0]
            flip_Z = smd_Z[0] + 2048
            
            dist_flipped = (wrap_distance(flip_X, ref_rot['rotX']) + 
                            wrap_distance(flip_Y, ref_rot['rotY']) + 
                            wrap_distance(flip_Z, ref_rot['rotZ']))

            # If the flipped version is mathematically closer to the game engine's idle pose,
            # Blender exported the 'opposite' pole. Flip the entire track!
            if dist_flipped < (dist_normal - 100):
                smd_X = [val + 2048 for val in smd_X]
                smd_Y = [2048 - val for val in smd_Y]
                smd_Z = [val + 2048 for val in smd_Z]

            # --- STEP B & C: Angle Wrapping and Continuous Track Scrubbing ---
            axes_data = [('rotX', smd_X, ref_rot['rotX']), 
                         ('rotY', smd_Y, ref_rot['rotY']), 
                         ('rotZ', smd_Z, ref_rot['rotZ'])]
            
            for axis_name, smd_track, ref_start_val in axes_data:
                # Step B: Shift the entire track into the correct 360-deg neighborhood
                difference = ref_start_val - smd_track[0]
                wrap_offset = int(round(difference / 4096.0) * 4096)
                
                if wrap_offset != 0:
                    smd_track = [val + wrap_offset for val in smd_track]

                # Step C: Internal Track Unwrapping (Prevent mid-animation spinning)
                for i in range(1, len(smd_track)):
                    diff = smd_track[i] - smd_track[i-1]
                    if diff > 2048:
                        # Jumped positive 180+, shift everything after down by 360
                        for j in range(i, len(smd_track)): smd_track[j] -= 4096
                    elif diff < -2048:
                        # Jumped negative 180+, shift everything after up by 360
                        for j in range(i, len(smd_track)): smd_track[j] += 4096
                        
                properties[axis_name] = smd_track


# =====================================================================
# --- DATA STREAM ENCODER ---
# =====================================================================
def encode_single_delta(delta):
    if -64 <= delta <= 63: return bytes([delta & 0x7F])
    elif -8192 <= delta <= 8191:
        if delta < 0: delta += (1 << 14)
        return bytes([0xC0 | (delta & 0x3F), (delta >> 6) & 0xFF])
    else: return encode_single_delta(max(-8192, min(delta, 8191)))

def create_mode3_block(value_timeline):
    if not value_timeline: return b'\x02\x00' 
    deltas = []
    accumulator = 0
    for value in value_timeline:
        delta = value - accumulator
        deltas.append(delta)
        accumulator = value
        
    encoded_payload = bytearray()
    i = 0
    while i < len(deltas):
        current_delta, run_length = deltas[i], 1
        for j in range(i + 1, len(deltas)):
            if deltas[j] == current_delta: run_length += 1
            else: break
        
        if run_length >= 2:
            encoded_payload.extend(encode_single_delta(current_delta))
            repeats_to_encode = run_length - 1
            while repeats_to_encode > 0:
                chunk_repeats = min(repeats_to_encode, 64)
                encoded_payload.append(0x80 | (chunk_repeats - 1))
                repeats_to_encode -= chunk_repeats
            i += run_length
        else:
            encoded_payload.extend(encode_single_delta(current_delta))
            i += 1
            
    if len(encoded_payload) % 2 != 0: encoded_payload.append(0x00)
    return struct.pack('<H', len(encoded_payload) + 2) + encoded_payload

def get_mode_code(data_list):
    if len(set(data_list)) <= 1:
        return "00" if (data_list[0] if data_list else 0) == 0 else "10"
    return "11"

def encode_data_chunk(chunk_data, chunk_num):
    print(f" > Encoding Chunk #{chunk_num}...")
    property_order = ['rotX', 'rotY', 'rotZ', 'posX', 'posY', 'posZ']
    if not chunk_data: return None
        
    all_bone_modes = []
    big_chunk_2_data = bytearray()
    
    for bone_id in sorted(chunk_data.keys()):
        bone_properties = chunk_data[bone_id]
        mode_codes = [get_mode_code(bone_properties[prop]) for prop in property_order]
        all_bone_modes.append("".join(mode_codes) + "010101")
        
        for i, prop_key in enumerate(property_order):
            data_list = bone_properties[prop_key]
            if mode_codes[i] == "10": big_chunk_2_data.extend(struct.pack('<h', data_list[0]))
            elif mode_codes[i] == "11": big_chunk_2_data.extend(create_mode3_block(data_list))
                
    big_chunk_1_string = "".join(all_bone_modes)
    if len(big_chunk_1_string) % 8 != 0: big_chunk_1_string += '0' * (8 - (len(big_chunk_1_string) % 8))
        
    swapped = "".join((c[2:4] + c[0:2]) if len(c) == 4 else c for c in [big_chunk_1_string[i:i+4] for i in range(0, len(big_chunk_1_string), 4)])
    doubly_swapped = "".join((c[4:8] + c[0:4]) if len(c) == 8 else c for c in [swapped[i:i+8] for i in range(0, len(swapped), 8)])
    final_byte_data_chunk1 = bytearray(int(doubly_swapped[i:i+8], 2) for i in range(0, len(doubly_swapped), 8))
    
    num_frames = len(chunk_data[sorted(chunk_data.keys())[0]][property_order[0]])
    ptr_bone_section = 0x18 
    ptr_anim_data = ptr_bone_section + len(final_byte_data_chunk1)
    ptr_88_padding = ptr_anim_data + len(big_chunk_2_data) + 8

    header = bytearray(32)
    header[2:4] = struct.pack('<H', num_frames)
    header[4:8] = b'\x77\x77\x77\x77'
    header[8:10] = struct.pack('<H', num_frames)
    header[10] = len(chunk_data) & 0xFF
    header[13] = 0x1E
    header[16:28] = struct.pack('<III', ptr_bone_section, ptr_anim_data, ptr_88_padding)
    
    return header + final_byte_data_chunk1 + big_chunk_2_data + (b'\x77' * 8) + (b'\x88' * 40)

# =====================================================================
# --- MAIN PROCESSING ---
# =====================================================================
def process_animation_file(filepath, chunk_sizes, reference_pose):
    filename = os.path.basename(filepath)
    output_filepath = os.path.splitext(filepath)[0] + '.ffa'
    print(f"\n{'='*40}\n Processing SMD: {filename}\n{'='*40}")
    
    try:
        with open(filepath, 'r') as f: lines = f.readlines()
    except Exception as e:
        print(f"Could not read file as text: {e}")
        return

    full_bone_data = {}
    property_names = ['posX', 'posY', 'posZ', 'rotX', 'rotY', 'rotZ']
    in_skeleton_section = False
    
    # Read SMD
    for line_text in lines:
        stripped_line = line_text.strip()
        if stripped_line == "skeleton": in_skeleton_section = True; continue
        if stripped_line == "end": in_skeleton_section = False; continue
        if not in_skeleton_section or not stripped_line or stripped_line.lower().startswith("time"): continue
        
        parts = stripped_line.split()
        if len(parts) < 7: continue
        
        try:
            bone_id = int(parts[0])
            group1 = [int(round(float(p) / DIVISOR_1)) for p in parts[1:4]]
            group2 = [int(round(float(p) / DIVISOR_2)) for p in parts[4:7]]
            
            if bone_id not in full_bone_data:
                full_bone_data[bone_id] = {prop: [] for prop in property_names}
                
            for i, prop_name in enumerate(property_names):
                full_bone_data[bone_id][prop_name].append((group1 + group2)[i])
        except (ValueError, IndexError): continue

    if not full_bone_data:
        print("No valid animation data was found.")
        return

    # ---> NEW: Run the math filter!
    align_to_reference_pose(full_bone_data, reference_pose)

    # Encode Chunks
    total_frames = len(full_bone_data[sorted(full_bone_data.keys())[0]][property_names[0]])
    encoded_chunks = []
    start_frame = 0
    for i, chunk_len in enumerate(chunk_sizes):
        if start_frame >= total_frames: break
        end_frame = start_frame + chunk_len
        sliced_data = {bid: {p: v[start_frame:end_frame] for p, v in props.items()} for bid, props in full_bone_data.items()}
        chunk_binary_data = encode_data_chunk(sliced_data, i + 1)
        if chunk_binary_data: encoded_chunks.append(chunk_binary_data)
        start_frame = end_frame
    
    if not encoded_chunks: return
        
    # File Assembly
    post_chunk_offset = 16 + sum(len(c) for c in encoded_chunks)
    if padding_needed := (4 - (post_chunk_offset % 4)) % 4: encoded_chunks[-1] += (b'\x77' * padding_needed)

    chunk_offsets, current_offset = [], 16
    for chunk in encoded_chunks:
        chunk_offsets.append(current_offset)
        current_offset += len(chunk)
    
    num_chunks = len(encoded_chunks)
    bump_section_offset = current_offset
    pop_section_offset = bump_section_offset + (num_chunks * 16)
    snap_section_offset = pop_section_offset + (num_chunks * 12)
    end_line_offset = snap_section_offset + (num_chunks * 16)

    final_file_data = bytearray(b'\x00\x00\x00\x00\x01\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00')
    for chunk in encoded_chunks: final_file_data.extend(chunk)

    for i in range(num_chunks):
        final_file_data.extend(b'\x00\x00\x00\x00\x02\x00\x00\x00')
        final_file_data.extend(struct.pack('<II', chunk_offsets[i], chunk_offsets[i] + 8))

    for i in range(num_chunks):
        line = bytearray(12)
        line[2:4] = b'\x01\x00'; line[3] = i & 0xFF; line[5] = 0x01; line[8:12] = b'\x00\x01\x00\x00'
        final_file_data.extend(line)

    for i in range(num_chunks):
        pop = pop_section_offset + (i * 12)
        final_file_data.extend(struct.pack('<I', bump_section_offset + (i * 16)))
        final_file_data.extend(b'\x01\x00\x0A\x00')
        final_file_data.extend(struct.pack('<II', pop, pop + 2))

    end_line = bytearray(20)
    end_line[0:4] = b'\x40\x44\x10\x40'
    end_line[8:11] = bytes([num_chunks & 0xFF, 0x00, num_chunks & 0xFF])
    end_line[12:20] = struct.pack('<II', snap_section_offset, bump_section_offset)
    
    final_file_data.extend(end_line)
    final_file_data[12:16] = struct.pack('<I', end_line_offset)

    try:
        with open(output_filepath, 'wb') as f_out: f_out.write(final_file_data)
        print(f"\nSUCCESS: Saved to '{os.path.basename(output_filepath)}' 👍")
    except IOError as e: print(f"\nERROR: {e}")

# =====================================================================
if __name__ == "__main__":
    tk_root = tk.Tk()
    tk_root.withdraw()

    ffa_file = None
    smd_files = []

    # Parse drag-and-drop arguments
    for arg in sys.argv[1:]:
        if arg.lower().endswith('.ffa'): ffa_file = arg
        elif arg.lower().endswith('.smd'): smd_files.append(arg)

    # Prompt if missing Reference FFA
    if not ffa_file:
        print("Select the Reference .ffa file (Original Game Animation)...")
        ffa_file = filedialog.askopenfilename(title="Select Original Reference .ffa", filetypes=[("FFA Files", "*.ffa")])
        if not ffa_file: sys.exit("No reference file selected. Exiting.")

    # Prompt if missing Target SMD
    if not smd_files:
        print("Select the .smd file(s) to convert...")
        filepaths = filedialog.askopenfilenames(title="Select Target .smd Files", filetypes=[("SMD Files", "*.smd")])
        smd_files = list(filepaths)
        if not smd_files: sys.exit("No SMD files selected. Exiting.")

    # Execute
    reference_pose = extract_reference_pose(ffa_file)

    chunk_input = input("\nEnter chunk lengths (e.g., 10,35,3): ")
    try: chunk_sizes = [int(size.strip()) for size in chunk_input.split(',')]
    except ValueError: sys.exit("Invalid chunk sizes.")
        
    for filepath in smd_files:
        process_animation_file(filepath, chunk_sizes, reference_pose)
        
    print("\n--- All Done. ---")
    input("\nPress Enter to exit.")