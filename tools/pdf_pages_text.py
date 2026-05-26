from pathlib import Path
import sys
from pypdf import PdfReader


def main():
    path = Path(sys.argv[1])
    pages = {int(x) for x in sys.argv[2:]}
    reader = PdfReader(str(path))
    for page_no in sorted(pages):
        text = reader.pages[page_no - 1].extract_text() or ""
        print("=" * 80)
        print(f"PAGE {page_no}")
        print(text)


if __name__ == "__main__":
    main()
