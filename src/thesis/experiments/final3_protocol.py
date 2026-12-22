"""Final3: common reduced batch transport; unchanged generation/gates/physics."""
from thesis.experiments import final2_generation as previous
from thesis.experiments import reduced_batch_v1 as reduced
VERSION="case2_final3_reduced_batch_v1"
METHODS=previous.METHODS
old=previous.old
propose=previous.propose
gate=previous.gate


class Protocol(previous.Protocol):
    __file__=__file__
    def __init__(self,method,extract=None):
        super().__init__(method,extract)
        self.VERSION=VERSION+"_"+method
    @staticmethod
    def schema(count):
        if count!=6:raise ValueError("six_slots_required")
        return reduced.schema()
    def prompt(self,image_manifest,count,generation,prior=None):
        if count!=6:raise ValueError("six_slots_required")
        text=super().prompt(image_manifest,count,generation,prior)
        marker="Each selector has exactly layout and order_id."
        if marker not in text:raise ValueError("historical_prompt_marker_missing")
        text=text.replace(marker,marker+" Each of the ten layout resource poses MUST be an array of exactly three finite numbers [x,y,yaw], WORLD metres and radians, never image pixels. Keep the named resource keys; choose order_id from the frozen catalog. Do not return the older named x/y/yaw pose objects.")
        # Keep the smoke-qualified transport wording, except its scope is now a campaign.
        return text+"\n\nREDUCED_BATCH_SIX_CAMPAIGN_V1\nOne request must return exactly six selectors in candidates. Server enum/cardinality constraints are checked strictly locally. Six slots are reserved; malformed, invalid, missing or duplicate output is never repaired/replaced. Extra entries are archived/counted, never evaluated. Each admitted candidate uses the unchanged common physical evaluator; only complete cycles have M/J."
