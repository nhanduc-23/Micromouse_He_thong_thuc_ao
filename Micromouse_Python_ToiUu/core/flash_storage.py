"""Sector Flash mô phỏng. Mỗi sa bàn được gắn với một tệp riêng."""


import os
from pathlib import Path
from tempfile import NamedTemporaryFile


FLASH_MAZE_ADDR = 0x08060000
FLASH_MAGIC_HEADER = 0x55AA1234
FLASH_SECTOR_SIZE = 128 * 1024
DEFAULT_FLASH_PATH = Path(__file__).resolve().parent.parent / "maze_flash.bin"




class FlashStorage:
    """Đọc và thay trọn ảnh sector sau khi ghi xong vào tệp tạm cùng thư mục."""


    def __init__(self, file_path=DEFAULT_FLASH_PATH):
        self.file_path = Path(file_path)


    def erase_maze_sector(self):
        """Đưa toàn bộ sector về trạng thái đã xóa."""
        return self.save_data(b"\xff")


    def save_data(self, data):
        """Ghi payload vào sector 128 KiB. Lỗi ghi giữ lại bản cũ."""
        if not 0 < len(data) <= FLASH_SECTOR_SIZE:
            return False
        temp_path = None
        try:
            self.file_path.parent.mkdir(parents=True, exist_ok=True)
            with NamedTemporaryFile(dir=self.file_path.parent, delete=False) as stream:
                temp_path = Path(stream.name)
                stream.write(bytes(data).ljust(FLASH_SECTOR_SIZE, b"\xff"))
            os.replace(temp_path, self.file_path)
            return True
        except OSError:
            return False
        finally:
            if temp_path is not None:
                temp_path.unlink(missing_ok=True)


    def read_data(self, size):
        """Trả về dữ liệu thực đọc để bộ giải nhận ra tệp thiếu hoặc bị cắt."""
        if size <= 0:
            return b""
        try:
            with self.file_path.open("rb") as stream:
                return stream.read(size)
        except OSError:
            return b""




_default_flash = FlashStorage()




def select_flash(path):
    """Chuyển vùng lưu của bản đồ hiện tại trước khi đọc hoặc ghi."""
    _default_flash.file_path = Path(path)




flash_save_data = _default_flash.save_data
flash_read_data = _default_flash.read_data
flash_erase_maze_sector = _default_flash.erase_maze_sector
