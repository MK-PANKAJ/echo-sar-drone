#!/usr/bin/env python3
"""
Download nvidia/LocateAnything-3B model weights.
Saves to: models/locate_anything/

Usage:
    python3 scripts/download_model.py
"""
import sys
from pathlib import Path


def main() -> int:
    dest = Path("models/locate_anything")
    if dest.exists() and any(dest.iterdir()):
        print(f"✅ Model already at {dest}")
        return 0

    print("Downloading nvidia/LocateAnything-3B from HuggingFace...")
    print("Size: ~6GB FP16  /  ~400MB with 4-bit quantisation at runtime")
    print("Requires: pip install transformers bitsandbytes huggingface_hub\n")

    try:
        from huggingface_hub import snapshot_download
        dest.mkdir(parents=True, exist_ok=True)
        snapshot_download(
            repo_id="nvidia/LocateAnything-3B",
            local_dir=str(dest),
            ignore_patterns=["*.msgpack", "flax_model*", "tf_model*"],
        )
        print(f"\n✅ Saved to {dest}")
        print("Run inference: python3 scripts/test_detector.py")
        return 0
    except ImportError:
        print("❌ Install: pip install huggingface_hub transformers bitsandbytes")
        return 1
    except Exception as e:
        print(f"❌ Download failed: {e}")
        return 1


if __name__ == "__main__":
    sys.exit(main())
