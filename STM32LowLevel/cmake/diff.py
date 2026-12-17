import sys

OFFSET = 0x08000000


def runDiff(originalFileName: str, newFileName: str):
    try:
        if originalFileName == newFileName:
            print(f"[diff.py] Cannot diff with itself!")
    except:
        pass

    try:
        originalFileHandler = open(originalFileName, "rb")
        newFileHandler = open(newFileName, "rb")
    except OSError as e:
        print(f"[diff.py] {e.strerror} from file: {e.filename}, closing...")

    num_bytes = 0
    num_of_diffs=0
    while True:
        originalChunk = originalFileHandler.read(1)
        newChunk = newFileHandler.read(1)

        # exit if both files reach EOF
        if not originalChunk and not newChunk:
            break

        # if length of the new chunk is zero, it means it hit EOF and the data present in the last firmware should be safe to be ignored.
        if originalChunk != newChunk and len(newChunk) != 0:
            print(f"Byte {num_bytes} differed!")
            num_of_diffs+=1
        # increment bytes read
        num_bytes += 1
    print(f"Hits: {num_of_diffs} bytes different")

if __name__ == "__main__":
    if len(sys.argv) < 3:
        print(
            f"python diff.py <original> <new>: <new> chunks will compose the delta file over CDC."
        )
        exit(1)
    runDiff(sys.argv[1], sys.argv[2])
