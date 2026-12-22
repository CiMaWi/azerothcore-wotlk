-- The Swift Brewfest Ram comes from the Brewfest boss only: the two ram racing apprentices do not sell it for gold
DELETE FROM `npc_vendor` WHERE `entry` IN (24468, 24510) AND `item` = 33977 AND `ExtendedCost` = 0;

-- Two holiday quests named another event than the one that shows their givers: Goldshire's Candy Bucket is Hallow's
-- End's (12, not Love is in the Air), The Grateful Dead is the Day of the Dead's (51, not Children's Week)
UPDATE `game_event_seasonal_questrelation` SET `eventEntry` = 12 WHERE `questId` = 12286 AND `eventEntry` = 8;
UPDATE `game_event_seasonal_questrelation` SET `eventEntry` = 51 WHERE `questId` = 13952 AND `eventEntry` = 10;
