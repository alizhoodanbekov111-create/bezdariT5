import json

def main():
    print(json.dumps({"protocol_version": "1.0", "supported_tasks": ["T5"],
                      "self_trained_rl": False, "preferred_speed_mps": None}, separators=(",", ":")))

if __name__ == '__main__':
    main()
