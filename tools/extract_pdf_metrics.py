from pathlib import Path
import re
import sys

from pypdf import PdfReader


KEYWORDS = [
    "metric", "evaluation", "evaluate", "benchmark", "valid", "syntax",
    "Chamfer", "CD", "Hausdorff", "IoU", "F1", "accuracy", "similarity",
    "coverage", "precision", "recall", "BLEU", "GPT", "CodeBLEU",
    "pass", "error", "CAD", "point", "shape"
]


def extract(path: Path):
    reader = PdfReader(str(path))
    pages = []
    for idx, page in enumerate(reader.pages):
        text = page.extract_text() or ""
        pages.append((idx + 1, text))
    return pages


def snippets(pages):
    hits = []
    for page_no, text in pages:
        compact = re.sub(r"\s+", " ", text)
        lower = compact.lower()
        for kw in KEYWORDS:
            pos = lower.find(kw.lower())
            if pos >= 0:
                start = max(0, pos - 450)
                end = min(len(compact), pos + 800)
                hits.append((page_no, kw, compact[start:end]))
                break
    return hits


def main():
    for arg in sys.argv[1:]:
        path = Path(arg)
        print("=" * 100)
        print(path)
        pages = extract(path)
        print("pages", len(pages))
        for page_no, kw, snippet in snippets(pages):
            print(f"\n--- page {page_no} keyword={kw} ---")
            print(snippet)


if __name__ == "__main__":
    main()
